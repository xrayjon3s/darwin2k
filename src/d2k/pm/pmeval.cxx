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

static char useMetric[MAX_METRICS];
static evaluationResult resultMsg;

static evaluator *ev;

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
  std::copy(active, active + nmetrics, useMetric);
}

void sendCfg(configuration *cfg, const char *moduleName) {
  resetTimer();
  if (evaluateCfg(ev, *cfg, useMetric, &resultMsg)) return;
  if (!theSimParser.ok()) {
    logError("sendCfg");
    logPrintf("  the evaluator's parameter file has errors. exiting.\n");
    exit(-1);
  }
}

void handleReadyMessages(pmObject *obj) {
  if (obj->evalQueueEmpty()) obj->generateOffspring();

  if (auto rec = obj->removeEvalHead()) {
    obj->sendToEvaluator(std::move(rec), "local");
  }
}

int handleResultMessages(pmObject *obj) {
  resultsRecvd++;
  return obj->addResult(resultMsg);
}

int handleMessages(pmObject *obj) {
  handleReadyMessages(obj);
  handleResultMessages(obj);
  return 0;
}

int main(int argc, char *argv[]) {
  openLogFile("pm.log");

  if (argc != 3) {
    logPrintf("usage: %s p-file eval-p-file\n", argv[0]);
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

  const std::unique_ptr<evaluator> ownedEv =
      createEvaluator(argv[2], obj->metrics);
  if (!ownedEv) exit(-1);
  ev = ownedEv.get();

  pmMainLoop(obj.get(), argc, argv);

  return 0;
}
