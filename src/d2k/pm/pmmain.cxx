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

#include <pm.h>
#include <synDB.h>
#include <parseCfg.h>
#include <rtc.h>
#include <df.h>
#include <req.h>
#include <genOps.h>
#include <sys/time.h>
#include <unistd.h>

extern int cfgsSent, resultsRecvd, mutationsApplied, numEvaluators;
void writeScatterPlots(pmObject *obj);

double *bestMetric = NULL;
FILE **fitnessFP = NULL;
FILE *optimalStatsFP = NULL;

void checkMessages(void *data) {
  pmObject *obj = (pmObject *)(data);

  handleMessages(obj);
  obj->checkQueues();
}

static void getTime(struct timeval *t) {
#ifdef GET_TIME_OF_DAY_TWO_ARGS
  gettimeofday(t, NULL);
#else
  gettimeofday(t);
#endif
}

void evaluateInitialPopulation(pmObject *obj) {
  int i;
  cfgRecord *rec;

  printStatusMessage("Evaluating initial population.");

  for (i = 0; i < obj->initialPopulation->n; i++) {
    rec = new cfgRecord((configuration *)(obj->initialPopulation->list[i]),
			obj->params.numMetrics);
    obj->addToEvalQueue(rec);
  }
  delete obj->initialPopulation;
  obj->initialPopulation = 0;
}

int saveInitialPopulation(pmObject *obj) {
  int i;
  FILE *fp = fopen("initPop.l", "w");
  if (!fp) {
    logError("couldn't open initPop.l for output.\n");
    return 0;
  }
  for (i = 0; i < obj->initialPopulation->n; i++) {
    writeCfg((configuration *)(obj->initialPopulation->list[i]), fp);
    fprintf(fp, "\n");
  }
  fclose(fp);
  return 1;
}


void writeFitness(pmObject *obj) {
  int i;

#if 0
  if (!fitnessFP) {
    fitnessFP = new FILE *[obj->pdb->numMetrics()];
    bzero(fitnessFP, obj->pdb->numMetrics()*sizeof(void *));
  }
#endif
  if (!bestMetric) {
    bestMetric = new double[obj->pdb->numMetrics()];
  }

  //
  // figure out which best*.l files to write
  //
  int minMetric = 0, maxMetric, numOptimal;
  if (obj->pdb->selectionMode == populationDB::req) {
    metricSelector *s = obj->pdb->selector;
    if (s->currentIndex > 0) {
      minMetric = s->getGroup(s->currentIndex-1)->maxMetric+1;
    }
    maxMetric = obj->pdb->selector->currentGroup->maxMetric;
  } else {
    maxMetric = obj->pdb->numMetrics()-1;
  }

  numOptimal = obj->pdb->optimalCfgs->n;

  //
  // open optimalStats file if necessary
  //
  if (!optimalStatsFP) {
    optimalStatsFP = fopen("optimalStats", "w");
    if (!optimalStatsFP) {
      logError("writeFitness");
      logPrintf("  couldn't open optimalStats for output.\n");
      exit(-1);
    }
    fprintf(optimalStatsFP, "%d\n", obj->pdb->numMetrics());
  }
    

  //
  // next, find best in each metric among optimal set
  //
  for (i = 0; i < obj->pdb->numMetrics(); i++) {
    double avg = 0;
    cfgRecord *bestRec = NULL;

    for (int j = 0; j < numOptimal; j++) {
      cfgRecord *rec = (cfgRecord *)(obj->pdb->optimalCfgs->list[j]);

      avg += rec->fitness[i].raw;
      if (j == 0 || 
	  (obj->pdb->metricSense[i] && rec->fitness[i].raw > bestMetric[i]) || 
	  (!obj->pdb->metricSense[i] && rec->fitness[i].raw < bestMetric[i])) {
	bestMetric[i] = rec->fitness[i].raw;
	bestRec = rec;
      }
    }
    if (numOptimal) avg /= numOptimal; 
    if (i <= maxMetric) {
      fprintf(optimalStatsFP, "best%d %d %g\n",
	      i, obj->currentIndividual, bestMetric[i]);
      fprintf(optimalStatsFP, "avg%d %d %g\n",
	      i, obj->currentIndividual, avg);
    }
    if (bestRec && i >= minMetric && i <= maxMetric) {
      char str[200];
      sprintf(str, "best%d.l", i);
      FILE *bestfp = fopen(str, "w");
      if (bestfp) {
	writeCfg(bestRec->cfg, bestfp);
	fprintf(bestfp, "\n\n%d\n", bestRec->cfg->id);
	fclose(bestfp);
      } else {
	logError("writeFitness");
	logPrintf("couldn't open %s for output.\n", str);
      }
    }
  }
  fflush(optimalStatsFP);

  //
  // print stats that go to pm.log
  //
  logPrintf("%d\n", obj->currentIndividual);
  logPrintf("  totalCfgs      %d\n", obj->pdb->totalCfgs);
  logPrintf("  optimalCfgs    %d\n", obj->pdb->optimalCfgs->n);
  logPrintf("  feasibleCfgs   %d\n", obj->pdb->numFeasible);
  logPrintf("  evaluators     %d\n", numEvaluators);
  // was obj->freeQlen + obj->pendingQlen);

  if (obj->pdb->selectionMode == populationDB::req) {
    logPrintf("  weights: ");
    requirementGroup *group = obj->pdb->selector->currentGroup;
    for (i = 0; i < group->requirements->n; i++) {
      logPrintf("[%d] %.3f   ", group->getReq(i)->whichMetric,
		group->getReq(i)->weight());
    }
    logPrintf("\n");
  } else if (mdfWeightAssignment::weights) {
    logPrintf("  weights: ");
    for (i = 0; i < obj->pdb->numMetrics(); i++) {
      logPrintf("%g ", mdfWeightAssignment::weights[i]);
    }
    logPrintf("\n");
  } 
  for (i = 0; i < obj->pdb->numMetrics(); i++) {
    logPrintf("  %d [%d] %.6f %-32s best = %.3f\n", obj->currentIndividual, i, 
	      obj->pdb->sumAdj[i]/obj->pdb->totalCfgs,
	      obj->metrics.specs[i].name,
	      bestMetric[i]);
  } 

  if (obj->params.useAdaptiveMutation) {
    logPrintf("  %d mutation weights %.3f:  ", 
	      obj->currentIndividual,
	      obj->computeMutationProbability(1.0));
    for (i = 0; i < obj->mutOps->n; i++) {
      geneticOp *op = (geneticOp *)(obj->mutOps->list[i]);
      logPrintf("%.3f ", op->prob);
    }
    logPrintf("\n");
  }

}

void writeScatterPlots(pmObject *obj) {
  int i, k;
  char str[200];
  FILE *fp;

  sprintf(str, "scat%d", obj->currentIndividual);
  if (!(fp = fopen(str, "w"))) {
    logError("writeScatterPlots");
    logPrintf("  couldn't open scatter file %s\n", str);
    return;
  }

  for (int pass = 0; pass < 2; pass++) {
    for (i = 0; i < obj->pdb->cfgs->n; i++) {
      cfgRecord *rec = obj->pdb->getCfgRec(i);
      if (pass == 0 && rec->inOptimalSet ||
	  pass == 1 && !rec->inOptimalSet) {
	fprintf(fp, "%d ", i);
	for (k = 0; k < obj->params.numMetrics; k++) {
	  fprintf(fp, "%g ", rec->fitness[k].raw);
	}
	fprintf(fp, "\n");
      }
    }
    if (pass == 0) fprintf(fp, "&\n");
  }

  fclose(fp);
}

void evaluateIndividual(pmObject *obj) {
  evaluationResult resultMsg;
  cfgRecord *rec = NULL;
  int lastCfgId = -1;

  while (1) {
    checkDisplay();
    if (lastCfgId != obj->params.evaluateIndividual) {
      rec = obj->pdb->getCfgRecByID(obj->params.evaluateIndividual);
      lastCfgId = obj->params.evaluateIndividual;

      if (rec) {
	printStatusMessage("Evaluating cfg %d.", 
			   obj->params.evaluateIndividual);
	obj->addToEvalQueue(rec);
      } else {
	printStatusMessage("Couldn't find cfg %d for evaluation.\n", 
			   obj->params.evaluateIndividual);
      }
    }
    
    handleNewConnections(obj);
    handleReadyMessages(obj);

    if (rec && obj->freeQlen > 0) {
      obj->addToEvalQueue(rec);
    }

    obj->checkQueues();

    if (RTC_IS_OK(rtcRecvMessage(NULL, EVAL_RESULT_MSG_ID, &resultMsg,
				  0.1))) {
      cfgRecord *rec2 = obj->removeFromPendingQueue(resultMsg.id);

      if (rec2) {
	if (rec2->evalName) {
	  delete [] rec2->evalName;
	  rec2->evalName = NULL;
	}
	rec2->next = NULL;
	checkDisplay();
      } else {
	logError("evaluateIndividual");
	logPrintf("Couldn't find cfg in pendingQ: %d\n", resultMsg.id);
      }
    }
  }
}

void closeFiles(pmObject *obj) {
#if 0
  if (fitnessFP) {
    for (int i = 0; i < obj->pdb->numMetrics(); i++) {
      if (fitnessFP[i]) fclose(fitnessFP[i]);
    }
  }
#endif
  if (optimalStatsFP) fclose(optimalStatsFP);
}

static int lastPrintCnt = 0;
static int lastSaveCnt = 0;
static int lastOptimalSaveCnt = 0;

void doLogging(pmObject *obj) {
  char str[200];
  int saveInterval = obj->params.logAllOptimalSets ?
    obj->params.optimalLogInterval : obj->pdb->cfgs->n;
  if (saveInterval < obj->params.popSize) saveInterval = obj->params.popSize;

  // first, log optimalSet
  if (obj->currentIndividual - lastOptimalSaveCnt > saveInterval) {
    lastOptimalSaveCnt = obj->currentIndividual;
    if (obj->params.logAllOptimalSets) {
      sprintf(str, "opt%d.l", obj->currentIndividual);
      obj->pdb->writeOptimalSet(str);
      sprintf(str, "rm optimal.l; ln -s opt%d.l optimal.l", 
	      obj->currentIndividual);
      system(str);
    } else {
      obj->pdb->writeOptimalSet("optimal.l");
    }
    printStatusMessage("Logged optimal set.");
  }

  saveInterval = obj->params.logInterval > 0 ? obj->params.logInterval :
    obj->pdb->cfgs->n;
  if (saveInterval < obj->params.popSize) saveInterval = obj->params.popSize;

  if (obj->currentIndividual - lastSaveCnt >= saveInterval &&
      obj->pass > 0) { 
    lastSaveCnt = obj->currentIndividual;
    if (obj->params.logPopulation) {
      if (obj->params.logInterval > 0) {
	// write current population to new filename
	sprintf(str, "pop%d.l", obj->currentIndividual);
	obj->pdb->writePopulation(str);
      } else {
	// just write over old pop.l
	obj->pdb->writePopulation("pop.l");
      }
      printStatusMessage("Logged population.");
    }
  }
   
  if (obj->currentIndividual - lastPrintCnt >= 100) {
    lastPrintCnt = obj->currentIndividual;
    writeFitness(obj);
  }
}

void initializeActiveMetrics(pmObject *obj) {
  int i;
  char active[MAX_METRICS];

  if (obj->pdb->selectionMode == populationDB::req) {
    obj->pdb->selector->readActiveMetrics(active);
  } else {
    for (i = 0; i < obj->pdb->numMetrics(); i++) {
      active[i] = 1;
    }
  } 
  setActiveMetrics(active, obj->pdb->numMetrics());
}

void main(int argc, char *argv[]) {
  pmObject *obj;
  double startTime;
  struct timeval tp;
  int minFeasible;
  int lastReqAdvance = -1;
  char str[200];
  int advLimit, runLimit, minLimit;

  openLogFile("pm.log");

  if (argc != 2) {
    logPrintf("usage: %s p-file\n", 
	   argv[0]);
    closeLogFile();
    exit(-1);
  }

  initializeDB(initializePMDB);

  obj = readFiles(argv[1]);

  if (!obj) {
    logError("main");
    logPrintf("  readFiles(%s) failed. exiting.\n", argv[1]);
    exit(-1);
  }
  
  if (!obj->params.saveAndQuitAfterCreation) {
    initDisplay(argc, argv, obj, argv[1]);
    checkDisplay();
    initComm();
    initializeActiveMetrics(obj);
  }

  logPrintf("p-file: %s\n", argv[1]);

  minFeasible = obj->params.popSize/10;

  if (!obj->params.readPopulation) {
    printStatusMessage("Generating initial population.");
    generatePopulation(obj->embryos, obj->params.initPopSize,
		       obj->initialPopulation, obj->filters,
		       obj->params.creationTimeout);
    if (obj->params.saveAndQuitAfterCreation) {
      saveInitialPopulation(obj);
      exit(0);
    }
  }
  if (!obj->params.readPopulation || obj->params.reevaluatePopulation) {
    evaluateInitialPopulation(obj);
  } else if (obj->params.evaluateIndividual >= 0) {
    evaluateIndividual(obj);
  } else if (obj->params.readPopulation && !obj->params.reevaluatePopulation) {
    obj->pass = 1;
    printStatusMessage("Generating new configurations.");
    while (!obj->freeQueueEmpty()) {
      logPrintf(".");
      obj->generateOffspring();
      obj->checkQueues();
    }
    logPrintf("\n");
    writeScatterPlots(obj);
  }

  getTime(&tp);
  startTime = tp.tv_sec;
  resetTimer();

  advLimit = 100*obj->params.popSize;
  if (advLimit > 10000) advLimit = 10000;
  if (obj->params.minLimit < 0) {
    minLimit = 20*obj->params.popSize;
    if (minLimit > 2000) minLimit = 2000;
  } else minLimit = obj->params.minLimit;

  runLimit = obj->params.stageLimit;
  if (runLimit < obj->params.maxIndividuals) {
    runLimit = obj->params.maxIndividuals;
  }
  if (obj->params.debugLimit > 0) {
    runLimit = obj->params.debugLimit;
  }

  printStatusMessage("Entering main loop.");
  while (obj->currentIndividual < runLimit || !obj->pendingQueueEmpty()) {
    checkDisplay();
    rtcIdle(RTC_NO_WAIT);
    if (handleMessages(obj) && obj->pass == 0 || obj->pass == 2) {
      // timeout occurred; go ahead and start next pass.
      printStatusMessage("Pass %d timed out.", obj->pass);
      obj->pass++;
      if (obj->pass == 3) break;
      printStatusMessage("Decimating.\n");
      obj->pdb->decimate(obj->params.popSize);
      obj->lastImprovement = obj->currentIndividual;
      if (obj->params.saveAfterDecimation) {
	logPrintf("Wrote init.l\n");
	obj->pdb->writePopulation("init.l");
      }
      writeScatterPlots(obj);
    }
    rtcIdle(0.01);
    doLogging(obj);

    if (lastReqAdvance < 0 && obj->pdb->numFeasible > 0) {
      if (obj->pdb->selectionMode == populationDB::req) {
	logPrintf("first feasible cfg for group %d: [%d]\n",
		  obj->pdb->selector->currentIndex, obj->currentIndividual);
	sprintf(str, "firstFeasible%d.l", obj->pdb->selector->currentIndex);
      } else {
	logPrintf("first feasible cfg: [%d]\n", obj->currentIndividual);
	sprintf(str, "firstFeasible.l");
	if (obj->pdb->cfgs->n > obj->params.popSize) {
	  obj->pdb->decimate(obj->params.popSize);
	}
      }
      obj->pdb->writeOptimalSet(str);
      lastReqAdvance = obj->currentIndividual;
      runLimit = lastReqAdvance + obj->params.stageLimit;
      if (runLimit < obj->params.maxIndividuals) {
	runLimit = obj->params.maxIndividuals;
      }
      if (obj->params.stopAtMax && runLimit > obj->params.maxIndividuals) {
	runLimit = obj->params.maxIndividuals;
      }
    }

    ///////////////////////////////////////////////////////
    // see if we should move to the next requirement group
    ///////////////////////////////////////////////////////

    int timeSinceLast = obj->currentIndividual - lastReqAdvance;

    if (obj->pdb->selectionMode == populationDB::req && 
	obj->pdb->selector->currentIndex < obj->pdb->selector->groups->n-1 &&
	((obj->pdb->numFeasible >= minFeasible && 
	  (timeSinceLast > minLimit || 
	   obj->pdb->optimalCfgs->n > obj->pdb->cfgs->n*0.5)) ||
	 (obj->pdb->numFeasible > 0 && timeSinceLast > advLimit))) {
      char active[MAX_METRICS];

      if (obj->pdb->numFeasible < minFeasible) {
	logPrintf("too long at current requirement group: %d configurations\n",
		  100*obj->pdb->size());
      }
      sprintf(str, "optimal%d.l", obj->pdb->selector->currentIndex);
      obj->pdb->writeOptimalSet(str);
      logPrintf("wrote optimal set %s\n", str);
      writeScatterPlots(obj);
      sprintf(str, "init%d.l", obj->pdb->selector->currentIndex+1);
      obj->pdb->writePopulation(str);

      obj->pdb->advancementID = getNextCfgId();
      obj->fillFromCurrentPopulation();
      obj->pdb->nextRequirementGroup(1);
      if (obj->pdb->size() > obj->params.popSize && 
	  obj->pdb->optimalCfgs->n < obj->params.popSize) {
	obj->pdb->decimate(obj->params.popSize);
      }

      obj->pdb->selector->readActiveMetrics(active);
      setActiveMetrics(active, obj->pdb->numMetrics());
      runLimit = obj->currentIndividual + obj->params.stageLimit;
      if (runLimit < obj->params.maxIndividuals) {
	runLimit = obj->params.maxIndividuals;
      }
      if (obj->params.stopAtMax && runLimit > obj->params.maxIndividuals) {
	runLimit = obj->params.maxIndividuals;
      }

      lastReqAdvance = -1;
    }
    if (obj->currentIndividual > runLimit) {
      if (obj->pass != 2) {
	printStatusMessage("Starting pass 2.");
	obj->pass = 2;
      }
    } else if (obj->evalQueueEmpty() && !obj->freeQueueEmpty()) {
      obj->generateOffspring();
      obj->checkQueues();
    }


    ////////////////////////////////
    // check for timeout
    ////////////////////////////////

    if (obj->pass == 0 && obj->evalQueueEmpty() && obj->pendingQueueEmpty()) {
      printStatusMessage("Pass = 0, but eval & free queues empty.");
      logPrintf("currentIndividual: %d\n", obj->currentIndividual);
      fflush(stdout);
      break;
    }

    getTime(&tp);
    if (tp.tv_sec - startTime > obj->params.runTime*3600) {
      printStatusMessage("Reached time limit.");
      break;
    }
  }

  sendKillMessage();

  logPrintf("Generated %d configurations, max = %d\n",
	    obj->currentIndividual, obj->params.maxIndividuals);

  logPrintf("Done.\n");
  logPrintf("Individuals: %d\n", obj->currentIndividual);
  logPrintf("time: %d secs\n", (int)(tp.tv_sec-startTime));

  writeFitness(obj);
  writeScatterPlots(obj);
  closeFiles(obj);
  obj->pdb->writePopulation("final.l");
  obj->pdb->writeOptimalSet("finalOpt.l");
  closeLogFile();

  delete obj;
}

