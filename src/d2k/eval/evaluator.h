#ifndef INCevaluator_h
#define INCevaluator_h

#include <ptrList.h>
#include <messages.h>
#include <synObject.h>
#include <evComponent.h>

class path;
class configuration;
class evaluator;
class collisionDetector;
class controller;
class DEsolver;
class paramParser;
class taskParamRecord;
class synDisplay;

extern paramParser EVparser;

class evaluator : public synObject {
public:
  configuration *cfg;
  metricSpecifierList metricSpec;

  ptrList evComponents;
  ptrList metrics;
  ptrList taskParamRecs;

  double dt;
  double maxRealtime;
  int startPaused;
  double simTimeout;
  ulong startSecs;

  double currentTime;

  MAKE_COVER_FUNCTIONS(evaluator);
  DECLARE_PARENT_CLASS(synObject);

  evaluator(void);
  virtual ~evaluator(void);

  ///////////////////////////////////////////////////////
  // virtual functions
  ///////////////////////////////////////////////////////

  // reads evaluator-specific parameters from fname
  virtual int readParams(const char *fname);

  // allocates memory, sets initial configuration state
  virtual int init(configuration *cfg);

  // called after evaluateConfiguration to free memory allocated in init()
  virtual int cleanup(void);

  // setVariables is called after init(cfg)
  virtual int setVariables(const ptrList *taskParams) { return 1; }

  // evaluates the configuration set by init()
  virtual int evaluateConfiguration(void) { return 1; }
  
  // called at the end of initializeComponents()
  virtual int postComponentInit(void) { return 1; }

  //////////////////////
  // display functions
  //////////////////////
  virtual int usingDisplay(void);
  virtual int parseDisplayVariables(paramParser *p);
  virtual void setPauseState(int paused);
  virtual void initDisplay(void);
  virtual int updateDisplay(void);
  virtual void cleanupDisplay(void);

  virtual void initGUI(void);
  virtual int updateGUI(void);
  virtual void closeGUI(void);

  ////////////////////////////////////////////////////////////
  // non-virtual functions
  ////////////////////////////////////////////////////////////
  int initializeComponents(paramParser &p);
  void createMetricsFromSpecs(void);
  void resetTimer(void);
  int checkTimeout(void);
  int initializeAll(const char *pfilename);
  int updateComponents(void);
  int addEvComponent(evComponent *c);

  evComponent *getEvComponent(int i) {
    return (evComponent *)(evComponents.list[i]);
  }
  static evaluator *createEvaluatorFromFile(const char *pfilename);

  evComponent *getEvComponentByLabel(const char *className);
  evComponent *getEvComponentByClassID(int classID, int derivedOk = 1);
  int getEvComponentsByClassID(int classID, ptrList *l, int derivedOk = 1);

  // these have to be macros to translate classname to staticClassID
#define getEvComponentByClassName(classname, derivedOk)\
  getEvComponentByClassID(classname::staticClassID, derivedOk)
#define getEvComponentsByClassName(classname, l, derivedOk)\
  getEvComponentsByClassID(classname::staticClassID, l, derivedOk)

  metric *getMetric(int i) { return (metric *)(metrics.list[i]); }
  metric *getMetricByName(const char *className);
  taskParamRecord *getTaskParam(int i) { 
    return (taskParamRecord *)(taskParamRecs.list[i]); 
  }
  int numTaskParams(void) { return taskParamRecs.n; }

  void printMetrics(FILE *fp);

  #define GET_METRIC_BY_NAME(name) ((name *)getMetricByName(#name));
};

int initializeEvalDB(void);
extern synDisplay *theSynDisplay;
extern synDisplay *createSynDisplay(evaluator *ev);

#endif /* INCevaluator_h */


