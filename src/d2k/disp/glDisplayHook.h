#ifndef INCglDisplayHook_h
#define INCglDisplayHook_h

#include <forms.h>
#ifdef D2K_INTERNAL
#include <evaluatorGUI.h>
#else
#include <darwin2k/evaluatorGUI.h>
#endif

class glDisplayHook : d2kDisplayHook {
 public:
  MAKE_COVER_FUNCTIONS(glDisplayHook);
  DECLARE_PARENT_CLASS(d2kDisplayHook);

  // d2kComponent hooks
  virtual int readParams(paramParser *p);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int update(int &violated);

  // d2kDisplayHook methods
  virtual int usingDisplay(void) { return 1; }
  virtual void setPauseState(int paused);

  // new methods
  virtual int cleanup(void);
  virtual int initGUI(void);
  virtual int updateGUI(void);
  virtual int closeGUI(void);
};

class simDisplayGUI {
 public:
  std::vector<metric *> sdMetrics;
  FD_evalGUI *gui;
  double lastUpdateTime;
  d2kSimulator *eval;
  int paused;
  int punt;

  simDisplayGUI(d2kSimulator *e) {
    eval = e;
    gui = NULL;
    lastUpdateTime = -1e6;
    punt = 0;
  }
  ~simDisplayGUI(void);

  void setCfgID(int id);
  void init(std::vector<metric *> *metrics);
  int update(double time = -1.0);
  void close(void);
  void setPauseState(int paused);

  stateDependentMetric *getMetric(int i) {
    return (stateDependentMetric *)(sdMetrics[i]);
  }
};

#endif /* INCglDisplayHook_h */
