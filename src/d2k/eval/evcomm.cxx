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
//   $Id: evcomm.cxx,v 1.23 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: evcomm.cxx,v $
//   Revision 1.23  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.22  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#include <evaluator.h>
#pragma hdrstop

extern "C" {
#include <rtc.h>
}
#include <synDB.h>
#include <parseCfg.h>
#include <evcomm.h>
#include <signal.h>
#include <paramParser.h>

static evaluationResult evalResultMsg;
static evaluatorReadyMsgData evalReadyMsg;
static cfgMsgData cfgMsg;
static int checkLoad = 0;
static int killFlag = 0;
static double lastCheckSecs = -1;
static componentDB *compDB = NULL;
static int debug = 0;
static int numTaskParamsG;
static char d2kScriptDir[400] = "\0";
static int handleSignals = 0;
static ptrList cfgs;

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
  double dt;

  if (debug) return 0;

  //
  // if we recently checked the cpu status, don't bother re-checking
  //

  dt = getSecs() - lastCheckSecs;

  if (lastCheckSecs > 0 && dt < 15 && dt > 0) {
    logPrintf("last checked status %d seconds ago.\n", dt);
    return 0;
  }

  //
  // loop until system is idle or until we get a kill message
  //
  do {
    lastCheckSecs = getSecs();

    logPrintf("checking system usage.\n");
    busy = system("busy.pl");
    if (!busy) return 0;
    logPrintf("system is busy; sleeping...\n");
    if (busy == 1)
      rtcIdle(60.0);  // high load
    else
      rtcIdle(300.0);  // active terminals; sleep longer
  } while (busy && !receiveKillMessage());

  return killFlag;
}

void sendResultMessage(evaluator *ev) {
  int completionIndex;
  double scale = 1.0;
  int i;

  evalResultMsg.id = ev->cfg->id;
  evalResultMsg.numMetrics = ev->metricSpec.numMetrics;

#if 0
  for (int i = 0; i < ev->metrics.n; i++) {
    ev->getMetric(i)->print(stdout);
  }
#endif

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
        if (m->biggerIsBetter())
          evalResultMsg.raw[i] = m->lowLimit;
        else
          evalResultMsg.raw[i] = m->highLimit;
      }
      evalResultMsg.adj[i] = exp(-m->getStdVal());
    } else {
      logPrintf("Null metric %d in sendResultMessage\n", i);
      evalResultMsg.raw[i] = 0;
      evalResultMsg.std[i] = 1e6;
      evalResultMsg.adj[i] = 1e-6;
    }
    logPrintf("[%d] %s: raw = %f  std = %f  adj = %f\n", i, m->className(),
              evalResultMsg.raw[i], evalResultMsg.std[i], evalResultMsg.adj[i]);
  }
  logPrintf("id: %d\n", evalResultMsg.id);
  fflush(stdout);

  rtcSendMessage(PM_NAME, EVAL_RESULT_MSG_ID, &evalResultMsg);

  ev->cleanup();

  delete ev->cfg;
  ev->cfg = NULL;

  ev->dynoCleanup();
}

int sendReadyMessage(evaluator *ev) {
  int i;

  if (checkLoad && checkIdle()) return 0;

  if (RTC_IS_NOT_OK(
          rtcRecvMessage(PM_NAME, CFG_MSG_ID, &cfgMsg, RTC_NO_WAIT))) {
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

  configuration *cfg = parseConfigurationString(
      cfgMsg.str, compDB, cfgMsg.numModules, ev->numTaskParams());
  if (!cfg) {
    logError("sendReadyMessage");
    logPrintf("Error parsing configuration strings.  exiting.\n");
    bombHandler(-1);
  }
  cfg->id = cfgMsg.id;

  ///////////////////////
  // set active metrics
  ///////////////////////

  for (i = 0; i < ev->metrics.n; i++) {
    metric *m = ev->getMetric(i);
    m->active = 0;
  }

  if (ev->verboseLevel >= SO_DEBUG) logPrintf("active metrics: ");

  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    if (cfgMsg.useMetric[i]) {
      if (ev->verboseLevel >= SO_DEBUG) logPrintf("%d ", i);
      ev->getMetric(ev->metricSpec.specs[i].idx)->active = 1;
    }
  }
  if (ev->verboseLevel >= SO_DEBUG) {
    logPrintf("\n\n\nReceived cfg: \n");
    writeCfg(cfg, stdout);
    fflush(stdout);
  }
  cfgs.clear();
  cfgs.addPtr(cfg);
  ev->init(&cfgs);

  return 1;
}

evaluator *getInitMsg(void) {
  evaluatorInitData evalInitData;

  logPrintf("Waiting for initialization message.\n");
  rtcRecvMessage(PM_NAME, EVAL_INIT_MSG_ID, &evalInitData, RTC_BLOCK);

  logPrintf("Received initialization message.\n");

  evaluator *ev = NULL;
  d2kSimulator *sim =
      d2kSimulator::createD2kSimulatorFromFile(evalInitData.evalParamFile);
  if (!sim) {
    logError("getInitMsg");
    logPrintf("  couldn't create evaluator!\n");
    return NULL;
  }
  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim;
  } else {
    logError("getInitMsg");
    logPrintf("  an evaluator (not just a d2kSimulator) must be\n");
    logPrintf("  specified in the p-file\n");
    return 0;
  }

  theSimParser.QGET_INT(checkLoad);
  theSimParser.QGET_INT(handleSignals);

  if (strlen(evalInitData.evalComponentDB) > 0) {
    compDB = parseComponentFile(evalInitData.evalComponentDB);
    if (!compDB) {
      logError("getInitMsg");
      logPrintf("  Failed to parse componentDB file %s\n",
                evalInitData.evalComponentDB);
      exit(-1);
    }
  }

  numTaskParamsG = ev->numTaskParams();

  logPrintf("Waiting for metricSpecifier message.\n");
  rtcRecvMessage(PM_NAME, METRIC_SPEC_MSG_ID, &ev->metricSpec, RTC_BLOCK);
  logPrintf("Received metricSpecifier message.\n");

  ev->createMetricsFromSpecs();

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

  RTC_MESSAGE_TYPE msgs[] = {
      {EVAL_READY_MSG_NAME, EVAL_READY_MSG_FMT, EVAL_READY_MSG_ID,
       RTC_NO_QUEUE},
      {CFG_MSG_NAME, CFG_MSG_FMT, CFG_MSG_ID, RTC_QUEUE},
      {EVAL_RESULT_MSG_NAME, EVAL_RESULT_MSG_FMT, EVAL_RESULT_MSG_ID,
       RTC_NO_QUEUE},
      {EVAL_INIT_MSG_NAME, EVAL_INIT_MSG_FMT, EVAL_INIT_MSG_ID, RTC_QUEUE},
      {EVAL_STARTUP_MSG_NAME, EVAL_STARTUP_MSG_FMT, EVAL_STARTUP_MSG_ID,
       RTC_NO_QUEUE},
      {METRIC_SPEC_MSG_NAME, METRIC_SPEC_MSG_FMT, METRIC_SPEC_MSG_ID,
       RTC_QUEUE},
      {EVAL_KILL_MSG_NAME, EVAL_KILL_MSG_FMT, EVAL_KILL_MSG_ID, RTC_QUEUE}};

  sprintf(evalReadyMsg.moduleName, moduleName);

  logPrintf("Opening communications.\n");

  char *serverName = getenv("RTCHOST");
  if (!serverName) serverName = "localhost";

  for (i = 0; i < 100; i++) {
#if (RTC_MINOR_VERSION <= 5)
    if (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, moduleName, 1, 0))) {
      logError("initComm");
      logPrintf("Couldn't connect to the RTC server.\n");
    } else
      break;
    rtcIdle(60);
#else
    if (RTC_IS_NOT_OK(
            rtcOpenCommunications(serverName, moduleName, 1, 0, 60))) {
      logError("initComm");
      logPrintf("Couldn't connect to the RTC server.\n");
    } else
      break;
  }
#endif
    rtcRegisterMessages(7, msgs);

    for (i = 0; i < 100 && RTC_IS_NOT_OK(rtcConnect(PM_NAME, 5.0)); i++) {
      rtcIdle(5);
    }

    if (RTC_IS_NOT_OK(rtcConnectionAlive(PM_NAME))) {
      logError("initComm");
      logPrintf("Couldn't connect to PM.\n");
      exit(-1);
    }

    debug = getenv("EVAL_DEBUG") ? 1 : 0;
    logPrintf("Debug: %d\n", debug);

    if (debug == 1 || getenv("EVAL_BOMB_HANDLERS")) {
      if (signal(SIGSEGV, (void (*)(int))bombHandler) == SIG_ERR) {
        logError("initComm");
        logPrintf("Couldn't register SIGSEGV handler.\n");
      }
      if (signal(SIGBUS, (void (*)(int))bombHandler) == SIG_ERR) {
        logError("initComm");
        logPrintf("Couldn't register SIGBUS handler.\n");
      }
    }

#if (RTC_MINOR_VERSION < 8)
    rtcSubscribe(PM_NAME, EVAL_KILL_MSG_ID);
#else
  rtcSubscribe(PM_NAME, EVAL_KILL_MSG_ID, 0);
#endif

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
