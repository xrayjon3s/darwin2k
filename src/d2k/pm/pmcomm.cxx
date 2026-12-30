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
//   $Id: pmcomm.cxx,v 1.23 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pmcomm.cxx,v $
//   Revision 1.23  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <pm.h>
#include <synDB.h>
#include <rtc.h>
#include <parseCfg.h>
#include <genOps.h>
#include <ctype.h>

static char *serverName;
static cfgMsgData cfgMsg;
static cfgMsgData cfgMsg2;
static evaluatorReadyMsgData evalReadyMsg;
static evaluationResult resultMsg;

static std::multiset<std::string> evaluatorNames;

int cfgsSent = 0;
int resultsRecvd = 0;
static ulong startSecs;
static int debug;
int numEvaluators = 0;

int updateEvalHash(const char *evalName) {
  const auto name = evaluatorNames.find(evalName);
  if (name == evaluatorNames.end()) {
    logWarning("updateEvalHash");
    logPrintf("  unknown evaluator %s\n", evalName);
    return 0;
  }

  numEvaluators--;
  evaluatorNames.erase(name);
  return 1;
}

void resetTimer(void) { startSecs = (ulong)getSecs(); }

int checkTimeout(unsigned long timeout) {
  ulong secs = (ulong)getSecs();
  if (secs - startSecs > timeout) return 1;

  return 0;
}

void setActiveMetrics(char *active, int nmetrics) {
  for (int i = 0; i < nmetrics; i++) {
    cfgMsg.useMetric[i] = active[i];
  }
}

void sendCfg(configuration *cfg, char *moduleName) {
  const std::string text = cfgToText(*cfg);
  if (text.size() >= sizeof(cfgMsg.str)) {
    logError("sendCfg");
    logPrintf("  configuration %d is too long for a message\n", cfg->id);
    return;
  }
  strcpy(cfgMsg.str, text.c_str());
  cfgMsg.id = cfg->id;

  rtcSendMessage(moduleName, CFG_MSG_ID, &cfgMsg);
  cfgsSent++;
}

void handleNewConnections(pmObject *obj) {
  while (RTC_IS_OK(
      rtcRecvMessage(NULL, EVAL_STARTUP_MSG_ID, &evalReadyMsg, RTC_NO_WAIT))) {
    evaluatorNames.insert(evalReadyMsg.moduleName);

    numEvaluators++;
    logPrintf("evaluator %s connected [total %d].\n", evalReadyMsg.moduleName,
              numEvaluators);
    rtcSendMessage(evalReadyMsg.moduleName, EVAL_INIT_MSG_ID, &obj->evData);

    rtcSendMessage(evalReadyMsg.moduleName, METRIC_SPEC_MSG_ID, &obj->metrics);
  }
}

void handleReadyMessages(pmObject *obj) {
  while (RTC_IS_OK(
      rtcRecvMessage(NULL, EVAL_READY_MSG_ID, &evalReadyMsg, RTC_NO_WAIT))) {
    if (obj->pass == 2) {
      // don't want to evaluate any more configurations
      rtcSendMessage(evalReadyMsg.moduleName, EVAL_KILL_MSG_ID, NULL);
    } else if (obj->evalQueueEmpty() || !obj->freeQueueEmpty()) {
      freeEvaluator *eval = new freeEvaluator;
      sprintf(eval->moduleName, evalReadyMsg.moduleName);
      obj->addToFreeQueue(eval);
    } else {
      // send 2 cfgs to increase efficiency
      for (int i = 0; i < 2; i++) {
        if (obj->evalQueueEmpty()) obj->generateOffspring();

        cfgRecord *rec = obj->removeEvalHead();
        if (rec) {
          rec->evalName = new char[strlen(evalReadyMsg.moduleName) + 1];
          strcpy(rec->evalName, evalReadyMsg.moduleName);
          sendCfg(rec->cfg, evalReadyMsg.moduleName);
          obj->addToPendingQueue(rec);
        }
      }
    }
  }
}

int handleCfgMessages(pmObject *obj) {
  if (RTC_IS_OK(rtcRecvMessage(NULL, CFG_MSG_ID, &cfgMsg2, 0.0))) {
    logPrintf("[1] Received configuration %d from the hand of god\n",
              cfgMsg2.id);

    if (debug) {
      logPrintf("configuration string:\n");
      logPrintf("%s\n", cfgMsg2.str);
    }

    configuration *cfg = cfgFromText(cfgMsg2.str, obj->compDB.get()).release();
    if (!cfg || cfg->numTaskParams() != obj->params.numTaskParams) {
      delete cfg;
      printStatusMessage("ERROR in handleCfgMessages");
      printStatusMessage("  couldn't read the configuration.\n");
      return 0;
    }
    cfg->id = getNextCfgId();
    printStatusMessage("Assigned id %d to new configuration\n", cfg->id);

    cfgRecord *rec = new cfgRecord(cfg, obj->params.numMetrics);
    obj->addToEvalQueueHead(rec);
  }

  return 1;
}

int handleResultMessages(pmObject *obj) {
  int deleted = 0;
  int received = 0;

  while (RTC_IS_OK(
      rtcRecvMessage(NULL, EVAL_RESULT_MSG_ID, &resultMsg, RTC_NO_WAIT))) {
    resetTimer();
    deleted = 0;
    cfgRecord *rec = obj->removeFromPendingQueue(resultMsg.id);
    resultsRecvd++;
    received = 1;

    if (!rec) {
      logPrintf("Couldn't find cfg in pendingQ: %d\n", resultMsg.id);
      return 0;
    }

    if (rec->evalName) {
      delete[] rec->evalName;
      rec->evalName = NULL;
    }

    /*
    for (int i = 0; i < obj->params.numMetrics; i++) {
      metricSpecifier *m = &obj->metrics[i];

      // test for NaN
      int invalid = isNan(resultMsg.raw[i]);

      if (obj->pass > 0 &&
          obj->pdb->sumAdj[i]/obj->pdb->cfgs->n > m->clipThresh
          && ((m->clipSign == 1 && resultMsg.raw[i] < m->clipMin) ||
              (m->clipSign == 0 && resultMsg.raw[i] > m->clipMin))) {
        delete rec;
        deleted = 1;

        obj->generateOffspring();
        obj->checkQueues();
        break;
      }
    }
    */

    if (!deleted) {
      for (int i = 0; i < rec->nm; i++) {
        rec->fitness[i].raw = resultMsg.raw[i];
        rec->fitness[i].std = resultMsg.std[i];

        if (resultMsg.adj[i] > 1e-100) {
          rec->fitness[i].adj = resultMsg.adj[i];
        } else {
          rec->fitness[i].adj = 1e-100;
        }
      }

      if (rec->cfg->id < obj->pdb->advancementID) {
        // need to re-evaluate this cfg and clear any subgraph-preserving
        // flags
        rec->cfg->id = getNextCfgId();
        resetAttachmentFlags(rec->cfg, SUBP);
        obj->addToEvalQueue(rec);
      } else {
        obj->addToPopulation(rec);
      }
    }
  }
  return received;
}

void writeBombCfg(cfgRecord *rec) {
  const std::string name = "bomb" + std::to_string(rec->cfg->id) + ".cfg.hjson";
  writeCfg(rec->cfg, name.c_str());
}

void checkConnections(pmObject *obj) {
  // move the configurations whose evaluator died back to the evaluation queue
  for (auto it = obj->pendingQ.begin(); it != obj->pendingQ.end();) {
    cfgRecord *rec = *it;
    if (rec->evalName && !RTC_IS_NOT_OK(rtcConnectionAlive(rec->evalName))) {
      ++it;
      continue;
    }

    if (!rec->evalName) {
      logWarning("checkConnections");
      logPrintf("  rec->evalName is NULL!\n");
      logPrintf("  id = %d\n", rec->cfg->id);
    } else if (updateEvalHash(rec->evalName)) {
      logPrintf("Connection died: %s\n", rec->evalName);
      writeBombCfg(rec);
    }

    it = obj->pendingQ.erase(it);
    obj->addToEvalQueue(rec);
  }

  obj->checkQueues();
}

int handleCmdMessages(pmObject *obj) {
  pmCmdMsg cmdMsg;
  int retval = 1;

  while (RTC_IS_OK(rtcRecvMessage(NULL, PM_CMD_MSG_ID, &cmdMsg, RTC_NO_WAIT))) {
    retval &= processCmd(obj, &cmdMsg);
  }

  return retval;
}

int handleMessages(pmObject *obj) {
  handleNewConnections(obj);
  handleReadyMessages(obj);
  handleResultMessages(obj);
  handleCfgMessages(obj);
  handleCmdMessages(obj);
  checkConnections(obj);
  if (debug) return 0;

  return checkTimeout(obj->params.commTimeout);
}

void sendKillMessage(void) {
  char cmd[200];

  rtcPublish(EVAL_KILL_MSG_ID, NULL);

  sprintf(cmd, "rtckill %s", serverName);
  system(cmd);
  if (bombFP) fclose(bombFP);
}

void initComm(void) {
  printStatusMessage("Opening communications.");

  RTC_MESSAGE_TYPE msgs[] = {
      {EVAL_READY_MSG_NAME, EVAL_READY_MSG_FMT, EVAL_READY_MSG_ID, RTC_QUEUE},
      {CFG_MSG_NAME, CFG_MSG_FMT, CFG_MSG_ID, RTC_QUEUE},
      {EVAL_RESULT_MSG_NAME, EVAL_RESULT_MSG_FMT, EVAL_RESULT_MSG_ID,
       RTC_QUEUE},
      {EVAL_INIT_MSG_NAME, EVAL_INIT_MSG_FMT, EVAL_INIT_MSG_ID, RTC_NO_QUEUE},
      {EVAL_STARTUP_MSG_NAME, EVAL_STARTUP_MSG_FMT, EVAL_STARTUP_MSG_ID,
       RTC_QUEUE},
      {METRIC_SPEC_MSG_NAME, METRIC_SPEC_MSG_FMT, METRIC_SPEC_MSG_ID,
       RTC_NO_QUEUE},
      {EVAL_KILL_MSG_NAME, EVAL_KILL_MSG_FMT, EVAL_KILL_MSG_ID, RTC_NO_QUEUE},
      {PM_CMD_MSG_NAME, PM_CMD_MSG_FMT, PM_CMD_MSG_ID, RTC_QUEUE}};

  logPrintf("Opening communications.\n");

  serverName = getenv("RTCHOST");
  if (!serverName) serverName = "localhost";

  logPrintf("RTCserver: %s\n", serverName);

#if (RTC_MINOR_VERSION <= 5)
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, PM_NAME, 1, 0))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#else
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, PM_NAME, 1, 0, 60))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#endif
  rtcRegisterMessages(8, msgs);
  resetTimer();

  debug = getenv("PM_DEBUG") ? 1 : 0;
}

void pmMessageIdle(double val) {
  if (val == 0.0) rtcIdle(RTC_NO_WAIT);
  rtcIdle(val);
}

int main(int argc, char *argv[]) {
  pmObject *obj;
  char *outputDir = NULL;
  char str[1000];

  if (argc != 2 && argc != 3) {
    logPrintf("usage: %s p-file <output-directory>\n", argv[0]);
    closeLogFile();
    exit(-1);
  }

  if (argc == 3) {
    outputDir = argv[2];
    sprintf(str, "%s/pm.log", outputDir);
    openLogFile(str);
  } else {
    openLogFile("pm.log");
  }

  initializeDB(initializePMDB);

  obj = readFiles(argv[1], outputDir);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }

  pmMainLoop(obj, argc, argv);

  return 0;
}
