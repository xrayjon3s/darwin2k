#ifndef INCcfgFilter_h
#define INCcfgFilter_h

class configuration;
class ptrHash;
class paramParser;

#include <pmComponent.h>

//////////////////////////////////////////////////////////////////////
//  cfgFilter - base class for filters
//////////////////////////////////////////////////////////////////////
class cfgFilter : public pmComponent {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(cfgFilter);
  DECLARE_PARENT_CLASS(pmComponent);

  virtual int acceptable(configuration *cfg) const = 0;
  virtual int readParams(paramParser *p);
};

//////////////////////////////////////////////////////////////////////
//  dofFilter - filters based on allowable # DOFs
//////////////////////////////////////////////////////////////////////
class dofFilter : public cfgFilter {
public:
  int min, max;

  MAKE_COVER_FUNCTIONS(dofFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  dofFilter(void) { min = 0; max = 8; }

  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

//////////////////////////////////////////////////////////////////////
//  endPointFilter - filters based on allowable # endpoints
//////////////////////////////////////////////////////////////////////
class endPointFilter : public cfgFilter {
public:
  int min, max;
  
  MAKE_COVER_FUNCTIONS(endPointFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  endPointFilter(void) { min = max = 1; }

  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

//////////////////////////////////////////////////////////////////////
//  moduleRedundancyFilter - filters based on whether any
//    pairs of connected modules are allowable or not
//////////////////////////////////////////////////////////////////////
class moduleRedundancyFilter : public cfgFilter {
public:
  ptrHash *illegalPairs;

  MAKE_COVER_FUNCTIONS(moduleRedundancyFilter);
  DECLARE_PARENT_CLASS(cfgFilter);

  moduleRedundancyFilter(void);
  int pairAcceptable(int moduleID1, int connID1,
		     int moduleID2, int connID2) const;
  virtual int readParams(paramParser *p);
  virtual int acceptable(configuration *cfg) const;
};

int applyFilters(configuration *cfg, ptrList *filters);

#endif /* INCcfgFilter_h */
