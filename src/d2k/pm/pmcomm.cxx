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
#include <cfgEvaluation.h>
#include <messageLink.h>
#include <synDB.h>
#include <parseCfg.h>
#include <genOps.h>

#include <map>
#include <set>

static messageLink pmLink(PM_NAME);
static char useMetric[MAX_METRICS];
/// the evaluators that have been initialized
static std::set<std::string> evaluatorNames;

int cfgsSent = 0;
int resultsRecvd = 0;
static double startSecs;
int numEvaluators = 0;

void resetTimer(void) { startSecs = getSecs(); }

void setActiveMetrics(char *active, int nmetrics) {
  std::copy(active, active + nmetrics, useMetric);
}

void sendCfg(configuration *cfg, const char *moduleName) {
  cfgMsgData msg;
  msg.id = cfg->id;
  std::copy(useMetric, useMetric + MAX_METRICS, msg.useMetric);
  msg.text = cfgToText(*cfg);
  // If this fails, checkConnections() puts the configuration back.
  if (pmLink.send(moduleName, CFG_MSG_ID, packCfgMessage(msg))) cfgsSent++;
}

void handleNewConnections(pmObject *obj) {
  std::string name;
  while (pmLink.receive(EVAL_STARTUP_MSG_ID, NULL, 0, &name)) {
    if (!pmLink.sendStruct(name, EVAL_INIT_MSG_ID, obj->evData) ||
        !pmLink.sendStruct(name, METRIC_SPEC_MSG_ID, obj->metrics)) {
      continue;
    }
    evaluatorNames.insert(name);
    numEvaluators = isize(evaluatorNames);
    logPrintf("evaluator %s connected [total %d].\n", name.c_str(),
              numEvaluators);
  }
}

void handleReadyMessages(pmObject *obj) {
  std::string name;
  while (pmLink.receive(EVAL_READY_MSG_ID, NULL, 0, &name)) {
    if (!pmLink.isConnected(name)) continue;
    if (obj->pass == 2) {
      // don't want to evaluate any more configurations
      pmLink.send(name, EVAL_KILL_MSG_ID);
    } else if (obj->evalQueueEmpty() || !obj->freeQueueEmpty()) {
      obj->addToFreeQueue(name);
    } else {
      // send 2 cfgs to increase efficiency
      for (int i = 0; i < 2; i++) {
        if (obj->evalQueueEmpty()) obj->generateOffspring();
        if (auto rec = obj->removeEvalHead()) {
          obj->sendToEvaluator(std::move(rec), name);
        }
      }
    }
  }
}

static void handleCfgMessages(pmObject *obj) {
  std::string data;
  while (pmLink.receive(CFG_MSG_ID, &data)) {
    cfgMsgData msg;
    std::unique_ptr<configuration> cfg;
    if (unpackCfgMessage(data, &msg)) {
      logPrintf("Received configuration %d from the hand of god\n", msg.id);
      cfg = cfgFromText(msg.text, obj->compDB.get());
    }
    if (!cfg || cfg->numTaskParams() != obj->params.numTaskParams) {
      printStatusMessage("ERROR in handleCfgMessages");
      printStatusMessage("  couldn't read the configuration.\n");
      continue;
    }
    cfg->id = getNextCfgId();
    printStatusMessage("Assigned id %d to new configuration\n", cfg->id);

    obj->addToEvalQueueHead(
        std::make_unique<cfgRecord>(std::move(cfg), obj->params.numMetrics));
  }
}

int handleResultMessages(pmObject *obj) {
  int received = 0;
  evaluationResult result;
  while (pmLink.receiveStruct(EVAL_RESULT_MSG_ID, &result)) {
    resetTimer();
    resultsRecvd++;
    received = 1;
    obj->addResult(result);
  }
  return received;
}

static void writeBombCfg(cfgRecord *rec) {
  const std::string name = "bomb" + std::to_string(rec->cfg->id) + ".cfg.hjson";
  writeCfg(rec->cfg.get(), name.c_str());
}

/// Takes back the configurations of the evaluators that died.
static void checkConnections(pmObject *obj) {
  for (auto it = evaluatorNames.begin(); it != evaluatorNames.end();) {
    const std::string name = *it;
    if (pmLink.isConnected(name)) {
      ++it;
      continue;
    }
    logPrintf("Connection died: %s\n", name.c_str());
    it = evaluatorNames.erase(it);
  }
  numEvaluators = isize(evaluatorNames);

  std::set<std::string> dead;
  std::vector<std::unique_ptr<cfgRecord>> lost;
  for (auto it = obj->pendingQ.begin(); it != obj->pendingQ.end();) {
    const std::string name = (*it)->evalName;
    if (evaluatorNames.count(name)) {
      ++it;
      continue;
    }
    // The evaluator was simulating the first one that it got.
    if (dead.insert(name).second) {
      (*it)->numCrashes++;
      writeBombCfg(it->get());
    }
    lost.push_back(std::move(*it));
    it = obj->pendingQ.erase(it);
  }

  for (auto &rec : lost) {
    rec->evalName.clear();
    if (rec->numCrashes < 2) {
      obj->addToEvalQueue(std::move(rec));
      continue;
    }
    // Don't let it stop all evaluators.
    logWarning("checkConnections");
    logPrintf("  giving up on configuration %d\n", rec->cfg->id);
    evaluationResult result;
    setWorstResult(rec->cfg->id, obj->params.numMetrics, &result);
    obj->addToPendingQueue(std::move(rec));
    obj->addResult(result);
  }
  obj->checkQueues();
}

static void handleCmdMessages(pmObject *obj) {
  pmCmdMsg msg;
  while (pmLink.receiveStruct(PM_CMD_MSG_ID, &msg)) processCmd(obj, &msg);
}

int handleMessages(pmObject *obj) {
  handleNewConnections(obj);
  handleReadyMessages(obj);
  handleResultMessages(obj);
  handleCfgMessages(obj);
  handleCmdMessages(obj);
  checkConnections(obj);
  return getSecs() - startSecs > obj->params.commTimeout;
}

void sendKillMessage(void) {
  pmLink.sendToAll(EVAL_KILL_MSG_ID);
  pmLink.close();
}

void initComm(void) {
  if (!listenAsPM(&pmLink)) exit(-1);
  printStatusMessage("Waiting for evaluators at port %d.", pmLink.port());
  resetTimer();
}

void pmMessageIdle(double val) { pmLink.idle(val); }

int main(int argc, char *argv[]) {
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

  const std::unique_ptr<pmObject> obj = readFiles(argv[1], outputDir);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }

  pmMainLoop(obj.get(), argc, argv);

  return 0;
}
