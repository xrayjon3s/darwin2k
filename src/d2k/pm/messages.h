//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
// CVS ID:
//   $Id: messages.h,v 1.7 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: messages.h,v $
//   Revision 1.7  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCmessages_h
#define INCmessages_h

#ifdef D2K_INTERNAL
# include <metrics.h>
#else
# include <darwin2k/metrics.h>
#endif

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

//////////////////////////////////////////////////////////////////////
//
// pmCmdMessage
//
//////////////////////////////////////////////////////////////////////

class pmCmdMsg {
public:
  enum { EMPTY = 0, EXIT, NEXT_GROUP, DECIMATE, SET_VAR, WRITE_SETS };
  int cmd;
  int ival;
  double dval;
  char str[100];
};

#define PM_CMD_MSG_NAME "pmCmd"
#define PM_CMD_MSG_ID 9
#define PM_CMD_MSG_FMT "{int,int,double,[100:char]}"

#endif /* INCmessages_h */













