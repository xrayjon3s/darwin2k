#ifndef INCreq_h
#define INCreq_h

class cfgRecord;
class metricSpecifierList;
class ptrList;

class requirement {
public:
  double thresh;
  int priority;
  int whichMetric;
  int relOp;
  mdfFPC *fpc;
  int satisfied;

  requirement(int WhichMetric, int priority, int relOp, double thresh);
  ~requirement(void);
  double weight(void);
  int acceptable(cfgRecord *cfg);
  void reset(void) { satisfied = 0; }
  void print(void);
};

class requirementGroup {
public:
  int priority;
  ptrList *requirements;
  int satisfied;
  int maxMetric;

  requirementGroup(int priority);
  ~requirementGroup(void);

  int acceptable(cfgRecord *cfg);
  int chooseMetric(void);
  void reset(void);
  void print(void);
  
  requirement *getReq(int i) { return (requirement *)(requirements->list[i]); }
};

class metricSelector {
public:
  int currentIndex;
  ptrList *groups;
  ptrList *requirements;
  requirementGroup *currentGroup;

  metricSelector(metricSpecifierList *spec);
  ~metricSelector();

  int acceptable(cfgRecord *cfg);
  int chooseMetric(void) { return currentGroup->chooseMetric(); }
  void reset(void);
  void print(void);
  int moveToNext(void);
  int satisfied(void) { return currentGroup->satisfied; }

  requirement *getReq(int i) { return (requirement *)(requirements->list[i]); }
  requirementGroup *getGroup(int i) { 
    return (requirementGroup *)(groups->list[i]); 
  }
  int onFinalGroup(void) { return (currentIndex == groups->n-1); }

  void readActiveMetrics(char active[]);  // active is MAX_METRICS long
};

#endif /* INCreq_h */
