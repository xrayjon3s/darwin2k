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
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#pragma hdrstop

extern "C" {
#include <rtc.h>
}
#include <synDB.h>
#include <parseCfg.h>
#include <evcomm.h>
#include <signal.h>
#include <sys/time.h>

static evaluationResult evalResultMsg;
static evaluatorReadyMsgData evalReadyMsg;
static cfgMsgData cfgMsg;
static int killFlag = 0;
static int lastCheckSecs = -1;
static componentDB *compDB = NULL;
static int debug;
static int numTaskParamsG;

extern int isNan(volatile double x);

void bombHandler(int sig) {
  char str[200];
  logPrintf("Caught signal %d\n", sig);
  logPrintf("configuration: id = %d\n", cfgMsg.id);
  sprintf(str, "bomb-%s.l", evalReadyMsg.moduleName);
  FILE *bombFP = fopen(str, "w");

  if (!bombFP) {
    logPrintf("couldn't open bomb file %s\n", str);
  }

  if (bombFP) fprintf(bombFP, "%s", cfgMsg.str);

  exit(-1);
}

void die(void) {
  logPrintf("exiting.\n");
  logPrintf("configuration: %d\n", cfgMsg.id);
  bombHandler(0);
}

int checkIdle(void) {
  int busy;
  struct timeval tp;
  int dt;

  if (debug) return 0;

  // 
  // if we recently checked the cpu status, don't bother re-checking
  //
#ifdef GET_TIME_OF_DAY_TWO_ARGS
  gettimeofday(&tp, NULL);
#else
  gettimeofday(&tp);
#endif

  dt = tp.tv_sec - lastCheckSecs;
  if (lastCheckSecs > 0 && dt < 15 && dt > 0) {
    logPrintf("last checked status %d seconds ago.\n", dt);
    return 0;
  }

  //
  // loop until system is idle or until we get a kill message
  //
  do {
#ifdef GET_TIME_OF_DAY_TWO_ARGS
    gettimeofday(&tp, NULL);
#else
    gettimeofday(&tp);
#endif
    lastCheckSecs = tp.tv_sec;

    logPrintf("checking system usage.\n");
    busy = system("bin/busy.pl");
    if (!busy) return 0;
    logPrintf("system is busy; sleeping...\n");
    if (busy == 1) rtcIdle(60.0);  // high load
    else rtcIdle(300.0);           // active terminals; sleep longer
  } while (busy && !receiveKillMessage());

  return killFlag;
}

void sendResultMessage(evaluator *ev) {
  int completionIndex;
  double scale = 1.0;
  int i;
  
  evalResultMsg.id = ev->cfg->id;
  evalResultMsg.numMetrics = ev->metricSpec.numMetrics;

  if (ev->metricSpec.scaleMetrics) {
    for (i = 0; i < ev->metricSpec.numMetrics; i++) {
      metric *m = ev->getMetric(ev->metricSpec.specs[i].idx);
      if (!strcmp(m->className(), "pathCompletionMetric")) {
	completionIndex = i;
	scale = m->getVal()*m->getVal();
	break;
      }
    }
  }
  
  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    metric *m = ev->getMetric(ev->metricSpec.specs[i].idx);
    if (m) {
      if (m->isStateDependent()) {
	((stateDependentMetric *)m)->mode = ev->metricSpec.specs[i].mode;
      } 
      evalResultMsg.raw[i] = m->getVal();
      evalResultMsg.std[i] = m->getStdVal();

      if (isNan(evalResultMsg.raw[i])) {
	// state-dependent metrics already trap this, so this
	// is just for non-state-dependent metrics

	logWarning("sendResultMessage");
	logPrintf("NaN detected in metric %s\n", m->className());
	if (m->biggerIsBetter()) evalResultMsg.raw[i] = m->lowLimit;
	else evalResultMsg.raw[i] = m->highLimit;
      }
      if (ev->metricSpec.scaleMetrics && i != completionIndex) {
	evalResultMsg.adj[i] = scale * exp(-m->getStdVal());
      } else {
	evalResultMsg.adj[i] = exp(-m->getStdVal());
      }
    } else {
      logPrintf("Null metric %d in sendResultMessage\n",
	     i);
      evalResultMsg.raw[i] = 0;
      evalResultMsg.std[i] = 1e6;
      evalResultMsg.adj[i] = 1e-6;
    }
    logPrintf("[%d] %s: raw = %f  std = %f  adj = %f\n", i, m->className(),
	   evalResultMsg.raw[i], evalResultMsg.std[i],
	   evalResultMsg.adj[i]);
  }
  logPrintf("id: %d\n", evalResultMsg.id);
  fflush(stdout);

  rtcSendMessage(PM_NAME, EVAL_RESULT_MSG_ID, &evalResultMsg);

  delete ev->cfg;
  ev->cfg = NULL;
  ev->cleanup();
}

int sendReadyMessage(evaluator *ev) {
  int i;

  if (checkIdle()) return 0;

  if (RTC_IS_NOT_OK(rtcRecvMessage(PM_NAME, CFG_MSG_ID, 
				   &cfgMsg, RTC_NO_WAIT))) {
    rtcSendMessage(PM_NAME, EVAL_READY_MSG_ID, &evalReadyMsg);
  
    while (!receiveKillMessage() && 
	   RTC_IS_NOT_OK(rtcRecvMessage(PM_NAME, CFG_MSG_ID, &cfgMsg, 10.0))) {
      logPrintf("Waiting for configuration message...\n");
    }

    logPrintf("[1] Received configuration %d.\n", cfgMsg.id);
  } else {
    logPrintf("[2] Received configuration %d.\n", cfgMsg.id);
  }
 
  if (debug) {
    logPrintf("configuration string:\n");
    logPrintf("%s\n", cfgMsg.str);
  }

  configuration *cfg = parseConfigurationString(cfgMsg.str, compDB,
						cfgMsg.numModules,
						ev->numTaskParams());
  if (!cfg) {
    logError("sendReadyMessage");
    logPrintf("Error parsing configuration strings.  exiting.\n");
    bombHandler(-1);
  }
  cfg->id = cfgMsg.id;

  ///////////////////////
  // set active metrics
  ///////////////////////

  logPrintf("active metrics: ");
  for (i = 0; i < ev->metrics.n; i++) {
    metric *m = ev->getMetric(i);
    m->active = 0;
  }

  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    if (cfgMsg.useMetric[i]) {
      logPrintf("%d ", i);  
      ev->getMetric(ev->metricSpec.specs[i].idx)->active = 1;
    }
  }
  logPrintf("\n");

  logPrintf("\n\n\nReceived cfg: \n");
  writeCfg(cfg, stdout);
  fflush(stdout);

  ev->init(cfg);

  return 1;
}

evaluator *getInitMsg(void) {
  evaluatorInitData evalInitData;

  logPrintf("Waiting for initialization message.\n");
  rtcRecvMessage(PM_NAME, EVAL_INIT_MSG_ID, &evalInitData, RTC_BLOCK);

  logPrintf("Received initialization message.\n");
  evaluator *ev = createEvaluatorByName(evalInitData.evalType);

  logPrintf("Waiting for metricSpecifier message.\n");
  rtcRecvMessage(PM_NAME, METRIC_SPEC_MSG_ID, &ev->metricSpec, RTC_BLOCK);
  logPrintf("Received metricSpecifier message.\n");

  ev->createMetricsFromSpecs();

  if (strlen(evalInitData.evalComponentDB) > 0) {
    compDB = parseComponentFile(evalInitData.evalComponentDB); 
    if (!compDB) {
      logError("getInitMsg");
      logPrintf("  Failed to parse componentDB file %s\n", 
	     evalInitData.evalComponentDB);
      exit(-1);
    }
  }

  if (!ev->initializeAll(evalInitData.evalParamFile)) {
    logError("getInitMsg");
    logPrintf("  Error reading parameter file %s.\nExiting.\n",
	   evalInitData.evalParamFile);
    delete ev;
    ev = NULL;
  }

  numTaskParamsG = ev->numTaskParams();

  return ev;
}

int receiveKillMessage(void) {
  rtcIdle(RTC_NO_WAIT);
  if (killFlag || 
      RTC_IS_OK(rtcRecvMessage(NULL, EVAL_KILL_MSG_ID, NULL, RTC_NO_WAIT)) ||
      RTC_IS_NOT_OK(rtcConnectionAlive(PM_NAME))) {
    killFlag = 1;
    return 1;
  }
  return 0;
}

evaluator *initComm(char *moduleName) {
  int i;

  RTC_MESSAGE_TYPE msgs[] = {{EVAL_READY_MSG_NAME, EVAL_READY_MSG_FMT,
			      EVAL_READY_MSG_ID, RTC_NO_QUEUE},
			     {CFG_MSG_NAME, CFG_MSG_FMT, CFG_MSG_ID,
			      RTC_QUEUE},
			     {EVAL_RESULT_MSG_NAME, EVAL_RESULT_MSG_FMT,
			      EVAL_RESULT_MSG_ID, RTC_NO_QUEUE},
			     {EVAL_INIT_MSG_NAME, EVAL_INIT_MSG_FMT,
			      EVAL_INIT_MSG_ID, RTC_QUEUE},
			     {EVAL_STARTUP_MSG_NAME, EVAL_STARTUP_MSG_FMT,
			      EVAL_STARTUP_MSG_ID, RTC_NO_QUEUE},
			     {METRIC_SPEC_MSG_NAME, METRIC_SPEC_MSG_FMT,
			      METRIC_SPEC_MSG_ID, RTC_QUEUE},
			     {EVAL_KILL_MSG_NAME, EVAL_KILL_MSG_FMT,
			      EVAL_KILL_MSG_ID, RTC_QUEUE}
  };
		
  sprintf(evalReadyMsg.moduleName, moduleName);

  logPrintf("Opening communications.\n");

  char *serverName = getenv("RTCHOST");
  if (!serverName) serverName = "localhost";

#if (RTC_MINOR_VERSION <= 5)
  if (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, moduleName, 1, 0))) {
    logError("initComm");
    logPrintf("Couldn't connect to the RTC server.\n");
    exit(-1);
  }
#else
  if (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, moduleName, 1, 0, 60))) {
    logError("initComm");
    logPrintf("Couldn't connect to the RTC server.\n");
    exit(-1);
  }
#endif
  rtcRegisterMessages(7, msgs);

  for (i = 0; i < 10 && RTC_IS_NOT_OK(rtcConnect(PM_NAME, 5.0)); i++) {
    rtcIdle(0.1);
  }

  if (RTC_IS_NOT_OK(rtcConnectionAlive(PM_NAME))) {
    logError("initComm");
    logPrintf("Couldn't connect to PM.\n");
    exit(-1);
  }

  debug = getenv("EVAL_DEBUG") ? 1 : 0;  
  logPrintf("Debug: %d\n", debug);

  if (debug == 0 || !getenv("EVAL_NO_HANDLERS")) {
    if (signal(SIGSEGV, (void (*)(int)) bombHandler) == SIG_ERR) {
      logError("initComm");
      logPrintf("Couldn't register SIGSEGV handler.\n");
    }
    if (signal(SIGBUS, (void (*)(int)) bombHandler) == SIG_ERR) {
      logError("initComm");
      logPrintf("Couldn't register SIGBUS handler.\n");
    }
  }

  rtcSubscribe(PM_NAME, EVAL_KILL_MSG_ID);

  logPrintf("Sending startup message.\n");
  rtcSendMessage(PM_NAME, EVAL_STARTUP_MSG_ID, &evalReadyMsg);

  evaluator *ev = getInitMsg();

  return ev;
}



#if 0

int sendReadyMessage(evaluator *ev) { return 0; }
void sendResultMessage(evaluator *ev) { }
int receiveKillMessage(void) { return 0; }
evaluator *initComm(char *moduleName) { return NULL; }
#endif
