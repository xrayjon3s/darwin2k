#ifndef INCmessages_h
#define INCmessages_h

#include <metric.h>

#define PM_NAME "populationManager"

#define TRIPLE_FMT "{double,double,double}"
#define QUATERNION_FMT "{double,double,double,double}"

//////////////////////////////////////////////////////////////////////
//
// evaluatorReady message
//
//////////////////////////////////////////////////////////////////////

class evaluatorReadyMsgData {
public:
  char moduleName[100];
};

#define EVAL_READY_MSG_NAME "evaluatorReadyMsg"
#define EVAL_READY_MSG_ID 0
#define EVAL_READY_MSG_FMT "{[100:char]}"
 


//////////////////////////////////////////////////////////////////////
//
// configurationString message
//
//////////////////////////////////////////////////////////////////////

#define MAX_METRICS 256
#define CFG_STR_LEN 15000
class cfgMsgData {
public:
  int id;             // unique id for configuration
  int numModules;
  char str[CFG_STR_LEN];
  char useMetric[MAX_METRICS];
};

#define CFG_MSG_NAME "configurationString"
#define CFG_MSG_ID 1
#define CFG_MSG_FMT "{int, int, [30[500:char]], [256:char]}"



//////////////////////////////////////////////////////////////////////
//
// metric result
//
//////////////////////////////////////////////////////////////////////
class evaluationResult {
public:
  int id;                      // cfg id
  int numMetrics;              // # metrics actuall used
  double raw[20];              // raw fitness values
  double std[20];             // standardized fitness values
  double adj[20];
};

#define EVAL_RESULT_MSG_NAME "evaluationResult"
#define EVAL_RESULT_MSG_ID 2
#define EVAL_RESULT_MSG_FMT "{int, int, [20:double], [20:double], [20:double]}"


//////////////////////////////////////////////////////////////////////
//
// evalInitMessage
//
//////////////////////////////////////////////////////////////////////

class evaluatorInitData {
public:
  char evalType[80];
  char evalParamFile[200];
  char evalComponentDB[200];
};

#define EVAL_INIT_MSG_NAME "evaluatorInit"
#define EVAL_INIT_MSG_ID 3
#define EVAL_INIT_MSG_FMT "{[80:char], [200:char], [200:char]}"

//////////////////////////////////////////////////////////////////////
//	
// evaluatorStartup
//
//////////////////////////////////////////////////////////////////////

#define EVAL_STARTUP_MSG_NAME "evalStartupMsg" 
#define EVAL_STARTUP_MSG_ID 5
#define EVAL_STARTUP_MSG_FMT EVAL_READY_MSG_FMT

//////////////////////////////////////////////////////////////////////
//
// metricSpecifierMsg
//
//////////////////////////////////////////////////////////////////////

class metricSpecifier {
public:
  stateDependentMetric::statMode mode;
  int idx;       // used on receiving end
  int op;
  int priority;
  double min, max, scale;
  double acceptanceThresh;
  char name[32];
};

class metricSpecifierList {
public:
  int numMetrics;
  int scaleMetrics;           // scale all metrics by path completion ?
  metricSpecifier specs[20];
};

#define METRIC_SPEC_MSG_NAME "metricSpecifier"
#define METRIC_SPEC_MSG_ID 6
#define METRIC_SPEC_MSG_FMT "{int, int, [20:{int, int, int, int, double, double, double, double, [32:char]}]}"



#define EVAL_KILL_MSG_NAME "evaluatorKill"
#define EVAL_KILL_MSG_ID 7
#define EVAL_KILL_MSG_FMT "NULL"

//////////////////////////////////////////////////////////////////////
//
// obstacleMsg
//
//////////////////////////////////////////////////////////////////////

#define OBSTACLE_MSG_NAME "obstacle"
#define OBSTACLE_MSG_ID 8
#define OBSTACLE_MSG_FMT "{int,double,[10:" TRIPLE_FMT "]}"

#endif /* INCmessages_h */













