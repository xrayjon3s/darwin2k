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
#include <cfgEvaluation.h>
#include <evaluationPool.h>

static char useMetric[MAX_METRICS];
static evaluationResult resultMsg;

// Either 'ev' evaluates the configurations, or, with the option -j, the pool.
static evaluator *ev;
static std::unique_ptr<evaluationPool> pool;

int cfgsSent = 0;
int resultsRecvd = 0;
static ulong startSecs;
int numEvaluators = 0;

//////////////////////////////////////////////////////////////////////
//
// stub functions - not used in standalone mode
//
//////////////////////////////////////////////////////////////////////
void handleNewConnections(pmObject *obj) {}

void checkConnections(pmObject *obj) {}

void sendKillMessage(void) { pool.reset(); }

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
  std::copy(active, active + nmetrics, useMetric);
}

static void exitWithBadParameters(void) {
  logError("sendCfg");
  logPrintf("  the evaluator's parameter file has errors. exiting.\n");
  exit(-1);
}

void sendCfg(configuration *cfg, const char *moduleName) {
  resetTimer();
  cfgsSent++;
  if (pool) {
    pool->submit(*cfg, useMetric);
  } else if (!evaluateCfg(ev, *cfg, useMetric, &resultMsg) &&
             !theSimParser.ok()) {
    exitWithBadParameters();
  }
}

// The pool gets more configurations than it has threads, so that these have
// something to do while a slow evaluation holds up the results of others. The
// number must not depend on the time: see evaluationPool.
static int numToSubmit(void) { return 4 * pool->numThreads(); }

void handleReadyMessages(pmObject *obj) {
  if (pool) {
    while (pool->numPending() < numToSubmit()) {
      if (obj->evalQueueEmpty()) obj->generateOffspring();
      auto rec = obj->removeEvalHead();
      if (!rec) break;
      obj->sendToEvaluator(std::move(rec), "pool");
    }
    return;
  }

  if (obj->evalQueueEmpty()) obj->generateOffspring();

  if (auto rec = obj->removeEvalHead()) {
    obj->sendToEvaluator(std::move(rec), "local");
  }
}

int handleResultMessages(pmObject *obj) {
  if (pool) {
    if (pool->numPending() == 0) return 0;
    if (!pool->next(&resultMsg)) exitWithBadParameters();
  }
  resultsRecvd++;
  return obj->addResult(resultMsg);
}

int handleMessages(pmObject *obj) {
  if (pool && obj->pass == 2) {
    // this was the last pass; use what is still being evaluated
    while (pool->numPending() > 0) handleResultMessages(obj);
    return 0;
  }
  handleReadyMessages(obj);
  handleResultMessages(obj);
  return 0;
}

int main(int argc, char *argv[]) {
  openLogFile("pm.log");

  int numThreads = 0;
  bool ok = true;
  if (argc > 2 && !strcmp(argv[1], "-j")) {
    char *end;
    numThreads = strtol(argv[2], &end, 10);
    ok = *argv[2] && !*end && numThreads > 0 && numThreads <= 1024;
    // pmMainLoop() needs the other arguments
    argv[2] = argv[0];
    argv += 2;
    argc -= 2;
  }
  if (!ok || argc != 3) {
    logPrintf("usage: %s [-j <threads>] p-file eval-p-file\n", argv[0]);
    closeLogFile();
    exit(-1);
  }

  initializeDB();
  initializeEvalDB();
  initializePMDB();

  const std::unique_ptr<pmObject> obj =
      readFiles(argv[1], NULL, INITIALIZE_EVAL_TYPES);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }

  std::unique_ptr<evaluator> ownedEv;
  if (numThreads > 0) {
    char logBase[400];
    obj->composeFilename(logBase, "evaluator");
    pool = evaluationPool::create(numThreads, argv[2], obj->metrics, logBase);
    if (!pool) exit(-1);
    numEvaluators = numThreads;
  } else {
    ownedEv = createEvaluator(argv[2], obj->metrics);
    if (!ownedEv) exit(-1);
    ev = ownedEv.get();
  }

  pmMainLoop(obj.get(), argc, argv);

  return 0;
}
