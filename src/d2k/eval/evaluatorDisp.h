#ifndef INCevaluatorDisp_h
#define INCevaluatorDisp_h

#include <forms.h>
#include <evaluatorGUI.h>

class evalDisplayGUI {
public:
  ptrList sdMetrics;
  FD_evalGUI *gui;
  double lastUpdateTime;
  evaluator *eval;
  int paused;
  int punt;

  evalDisplayGUI(evaluator *e) { 
    eval = e; gui = NULL; lastUpdateTime = -1e6; punt = 0;
  }
  ~evalDisplayGUI(void);
  
  void setCfgID(int id);
  void init(ptrList *metrics);
  int update(double time = -1.0);
  void close(void);
  void setPauseState(int paused);

  stateDependentMetric *getMetric(int i) { 
    return (stateDependentMetric *)(sdMetrics.list[i]); 
  }
};

void saveViewpoint(void);
int restoreViewpoint(void); // returns 1 if successful

#endif /* INCevaluatorDisp_h */

