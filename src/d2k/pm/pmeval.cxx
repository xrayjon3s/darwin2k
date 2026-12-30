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
//   $Id: pmeval.cxx,v 1.17 2002/07/26 14:01:17 xrayjones Exp $
//
// Change history:
//   $Log: pmeval.cxx,v $
//   Revision 1.17  2002/07/26 14:01:17  xrayjones
//   UPdated
//
//   Revision 1.16  2002/07/24 20:13:19  xrayjones
//   Minor updates
//
//   Revision 1.15  2002/01/30 03:55:53  xrayjones
//   Lots of changes
//
//   Revision 1.14  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.13  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <pm.h>
#include <d2kTypes.h>
#include <parseCfg.h>
#include <genOps.h>

static std::vector<configuration *> cfgs;
static cfgMsgData cfgMsg;
static evaluatorReadyMsgData evalReadyMsg;
static evaluationResult resultMsg;

static evaluator *ev;

int cfgsSent = 0;
int resultsRecvd = 0;
static ulong startSecs;
static int debug;
int numEvaluators = 0;

//////////////////////////////////////////////////////////////////////
//
// stub functions - not used in standalone mode
//
//////////////////////////////////////////////////////////////////////
void handleNewConnections(pmObject *obj) {}

void checkConnections(pmObject *obj) {}

void sendKillMessage(void) {}

void initComm(void) {}

void pmMessageIdle(double val) {}

//////////////////////////////////////////////////////////////////////
//
// useful functions
//
//////////////////////////////////////////////////////////////////////
void resetTimer(void) { startSecs = (unsigned long)getSecs(); }

int checkTimeout(void) {
  if (getSecs() - startSecs > 60) return 1;

  return 0;
}

void setActiveMetrics(char *active, int nmetrics) {
  logPrintf("in setActiveMetrics");
  for (int i = 0; i < nmetrics; i++) {
    cfgMsg.useMetric[i] = active[i];
    logPrintf("%d", cfgMsg.useMetric[i]);
  }
  logPrintf("\n");
}

int doEvaluation(configuration *origCfg) {
  int i;

  configuration *cfg = new configuration(*origCfg);
  cfg->id = origCfg->id;

  for (i = 0; i < isize(ev->metrics); i++) {
    metric *m = ev->getMetric(i);
    m->active = 0;
  }

  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    if (cfgMsg.useMetric[i]) {
      ev->getMetric(ev->metricSpec.specs[i].idx)->active = 1;
    }
  }

  if (ev->verboseLevel >= SO_INFO) {
    logPrintf("active metrics: ");
    for (i = 0; i < ev->metricSpec.numMetrics; i++) {
      if (cfgMsg.useMetric[i]) {
        logPrintf("%d ", i);
      }
    }
    logPrintf("\n");

    logPrintf("\n\n\nReceived cfg: \n");
    writeCfg(cfg, stdout);
    fflush(stdout);
  }

  cfgs.clear();
  cfgs.push_back(cfg);

  resetTimer();
  ev->resetTimer();

  if (!ev->init(&cfgs)) {
    logError("doEvaluation");
    logPrintf("  %s::init() failed\n", ev->className());
    return 0;
  }

  if (!ev->evaluateConfiguration()) {
    logPrintf("Failed to evaluation configuration %d\n", ev->cfg->id);
  }
  resultMsg.id = ev->cfg->id;
  resultMsg.numMetrics = ev->metricSpec.numMetrics;

  for (i = 0; i < ev->metricSpec.numMetrics; i++) {
    metric *m = ev->getMetric(ev->metricSpec.specs[i].idx);
    if (m) {
      if (m->isStateDependent()) {
        ((stateDependentMetric *)m)->mode = ev->metricSpec.specs[i].mode;
      }
      resultMsg.raw[i] = m->getVal();
      resultMsg.std[i] = m->getStdVal();

      if (isNan(resultMsg.raw[i])) {
        // state-dependent metrics already trap this, so this
        // is just for non-state-dependent metrics

        logWarning("sendResultMessage");
        logPrintf("NaN detected in metric %s\n", m->className());
        if (m->biggerIsBetter())
          resultMsg.raw[i] = m->lowLimit;
        else
          resultMsg.raw[i] = m->highLimit;
      }
      resultMsg.adj[i] = exp(-m->getStdVal());
    } else {
      logPrintf("Null metric %d in sendResultMessage\n", i);
      resultMsg.raw[i] = 0;
      resultMsg.std[i] = 1e6;
      resultMsg.adj[i] = 1e-6;
    }
    if (ev->verboseLevel >= SO_DEBUG) {
      logPrintf("[%d] %s: raw = %f  std = %f  adj = %f\n", i, m->className(),
                resultMsg.raw[i], resultMsg.std[i], resultMsg.adj[i]);
    }
  }

  ev->cleanup();
  delete ev->cfg;
  ev->cfg = NULL;

  if (!ev->dynoCleanup()) {
    logError("doEvaluation");
    logPrintf("%s::dynoCleanup() failed\n", ev->className());
    return 0;
  }

  return 1;
}

/// Gives a configuration that could not be evaluated the worst fitness.
static void setFailedResult(int id) {
  resultMsg.id = id;
  resultMsg.numMetrics = ev->metricSpec.numMetrics;
  for (int i = 0; i < ev->metricSpec.numMetrics; i++) {
    resultMsg.raw[i] = 0;
    resultMsg.std[i] = 1e6;
    resultMsg.adj[i] = 1e-6;
  }
}

void sendCfg(configuration *cfg, char *moduleName) {
  if (doEvaluation(cfg)) return;
  if (!theSimParser.ok()) {
    logError("sendCfg");
    logPrintf("  the evaluator's parameter file has errors. exiting.\n");
    exit(-1);
  }
  setFailedResult(cfg->id);
}

void handleReadyMessages(pmObject *obj) {
  if (obj->evalQueueEmpty()) obj->generateOffspring();

  cfgRecord *rec = obj->removeEvalHead();
  if (rec) {
    rec->evalName = new char[strlen(evalReadyMsg.moduleName) + 1];
    strcpy(rec->evalName, evalReadyMsg.moduleName);
    obj->addToPendingQueue(rec);
    sendCfg(rec->cfg, evalReadyMsg.moduleName);
  }
}

int handleResultMessages(pmObject *obj) {
  int deleted = 0;
  int received = 0;
  int i;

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

  if (!deleted) {
    for (i = 0; i < rec->nm; i++) {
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

  return received;
}

void writeBombCfg(cfgRecord *rec) {
  const std::string name = "bomb" + std::to_string(rec->cfg->id) + ".cfg.hjson";
  writeCfg(rec->cfg, name.c_str());
}

int handleMessages(pmObject *obj) {
  handleReadyMessages(obj);
  handleResultMessages(obj);
  return 0;
}

int main(int argc, char *argv[]) {
  pmObject *obj;

  openLogFile("pm.log");

  if (argc != 3) {
    logPrintf("usage: %s p-file eval-p-file\n", argv[0]);
    closeLogFile();
    exit(-1);
  }

  initializeDB();
  initializeEvalDB();
  initializePMDB();

  obj = readFiles(argv[1], NULL, INITIALIZE_EVAL_TYPES);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }

  ev = NULL;
  d2kSimulator *sim = d2kSimulator::createD2kSimulatorFromFile(argv[2]);
  if (!sim) {
    logError("getInitMsg");
    logPrintf("  couldn't create evaluator!\n");
    return 0;
  }
  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim;
  } else {
    logError("getInitMsg");
    logPrintf("  an evaluator (not just a d2kSimulator) must be\n");
    logPrintf("  specified in the p-file\n");
    exit(-1);
  }

  ev->metricSpec = obj->metrics;
  ev->createMetricsFromSpecs();

  if (!ev) {
    logError("main");
    logPrintf("  createEvaluatorFromFile(%s) failed. exiting.\n", argv[2]);
    exit(-1);
  }

  pmMainLoop(obj, argc, argv);

  return 0;
}
