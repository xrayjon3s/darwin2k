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

#include <systemIncs.h>
#include <evaluator.h>
#include <synDB.h>
#include <pm.h>
#include <sys/time.h>
#include <parseCfg.h>
#include <genOps.h>
#include <evaluator.h>

static cfgMsgData cfgMsg;
static evaluatorReadyMsgData evalReadyMsg;
static evaluationResult resultMsg;

static evaluator *ev;

int cfgsSent = 0;
int resultsRecvd = 0;
static ulong startSecs;
static int debug;
int numEvaluators = 0;

static FILE *bombFP = NULL;

void resetTimer(void) {
  struct timeval tp;
#ifdef GET_TIME_OF_DAY_TWO_ARGS
    gettimeofday(&tp, NULL);
#else
    gettimeofday(&tp);
#endif
  startSecs = tp.tv_sec;
}

int checkTimeout(void) {
  struct timeval tp;
#ifdef GET_TIME_OF_DAY_TWO_ARGS
    gettimeofday(&tp, NULL);
#else
    gettimeofday(&tp);
#endif
  if (tp.tv_sec - startSecs > 60) return 1;
  return 0;
}

void setActiveMetrics(char *active, int nmetrics) {   
  for (int i = 0; i < nmetrics; i++) {
    cfgMsg.useMetric[i] = active[i];
  }
}

void sendCfg(configuration *cfg, char *moduleName) { 
  storeCfg(cfg, cfgMsg.str);
  
  cfgMsg.id = cfg->id;
  cfgMsg.numModules = cfg->numPrototypes();

  //rtcSendMessage(moduleName, CFG_MSG_ID, &cfgMsg);
  cfgsSent++;
}

void handleNewConnections(pmObject *obj) {
}

void handleReadyMessages(pmObject *obj) {
}

int handleResultMessages(pmObject *obj) {
  int deleted = 0;
  int received = 0;
#if 0
  while (RTC_IS_OK(rtcRecvMessage(NULL, EVAL_RESULT_MSG_ID, &resultMsg,
				  RTC_NO_WAIT))) {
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
      delete [] rec->evalName;
      rec->evalName = NULL;
    }
    rec->next = NULL;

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
#endif
  return received;
}

void writeBombCfg(cfgRecord *rec) {
  if (!bombFP) {
    bombFP = fopen("bomb.l", "w");
  }
  if (bombFP) {
    writeCfg(rec->cfg, bombFP);
    fflush(bombFP);
  } else {
    logWarning("writeBombCfg");
    logPrintf("  couldn't open bomb.l for output.\n");
  }
}

void checkConnections(pmObject *obj) {
}

int handleMessages(pmObject *obj) {
}

void sendKillMessage(void) {
}

void initComm(void) {
}

void pmMessageIdle(double val) {
}

void main(int argc, char *argv[]) {
  pmObject *obj;

  openLogFile("pm.log");

  if (argc != 3) {
    logPrintf("usage: %s p-file eval-p-fil\n", 
	   argv[0]);
    closeLogFile();
    exit(-1);
  }

  initializeDB(initializeEvalDB);

  obj = readFiles(argv[1]);

  ev = evaluator::createEvaluatorFromFile(argv[2]);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }

  pmMainLoop(obj, argc, argv);
}

