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
//   $Id: pmmain.cxx,v 1.22 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pmmain.cxx,v $
//   Revision 1.22  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <pm.h>
#include <synDB.h>
#include <jsonValue.h>
#include <parseCfg.h>
#include <df.h>
#include <req.h>
#include <genOps.h>
#include <unistd.h>

extern int cfgsSent, resultsRecvd, mutationsApplied, numEvaluators;
void writeScatterPlots(pmObject *obj);

std::vector<double> bestMetric;
FILE **fitnessFP = NULL;
FILE *optimalStatsFP = NULL;
static int runLimit;
static int advLimit;
static int minLimit;
static bool exitRequested = false;
static int lastReqAdvance = -1;
static char str[1000], str2[200];

void checkMessages(void *data) {
  pmObject *obj = (pmObject *)(data);

  handleMessages(obj);
  obj->checkQueues();
}

void evaluateInitialPopulation(pmObject *obj) {
  printStatusMessage("Evaluating initial population: %d cfgs.",
                     isize(obj->initialPopulation));

  for (auto &cfg : obj->initialPopulation) {
    if (cfg->id == 0) cfg->id = getNextCfgId();
    obj->addToEvalQueue(
        std::make_unique<cfgRecord>(std::move(cfg), obj->params.numMetrics));
  }
  obj->initialPopulation.clear();
}

int saveInitialPopulation(pmObject *obj) {
  obj->composeFilename(str, "initPop.cfg.hjson");
  std::vector<json::Value> cfgs;
  for (const auto &cfg : obj->initialPopulation) {
    cfgs.push_back(cfgToJson(*cfg));
  }
  return writeConfigurations(std::move(cfgs), str);
}

void advanceToNextGroup(pmObject *obj) {
  char active[MAX_METRICS];

  if (obj->pdb->selectionMode != populationDB::req) {
    printStatusMessage("ERROR in advanceToNextGroup:");
    printStatusMessage("  not using requirement prioritization\n");
    return;
  }
  if (obj->pdb->selector->currentIndex >= isize(obj->pdb->selector->groups)) {
    printStatusMessage("WARNING in advanceToNextGroup");
    printStatusMessage("  already in final group\n");
    return;
  }

  sprintf(str2, "optimal%d.cfg.hjson", obj->pdb->selector->currentIndex);
  obj->composeFilename(str, str2);
  obj->pdb->writeOptimalSet(str);
  logPrintf("wrote optimal set %s\n", str);
  writeScatterPlots(obj);
  sprintf(str, "init%d.cfg.hjson", obj->pdb->selector->currentIndex + 1);
  obj->composeFilename(str, str2);
  obj->pdb->writePopulation(str);

  obj->pdb->advancementID = getNextCfgId();
  obj->fillFromCurrentPopulation();
  obj->pdb->nextRequirementGroup(1);
  if (obj->pdb->size() > obj->params.popSize &&
      isize(obj->pdb->optimalCfgs) < obj->params.popSize) {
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

void writeFitness(pmObject *obj) {
  int i;

  bestMetric.resize(obj->pdb->numMetrics());

  //
  // figure out which best*.l files to write
  //
  int minMetric = 0, maxMetric, numOptimal;
  if (obj->pdb->selectionMode == populationDB::req) {
    metricSelector *s = obj->pdb->selector.get();
    if (s->currentIndex > 0) {
      minMetric = s->getGroup(s->currentIndex - 1)->maxMetric + 1;
    }
    maxMetric = obj->pdb->selector->currentGroup->maxMetric;
  } else {
    maxMetric = obj->pdb->numMetrics() - 1;
  }

  numOptimal = isize(obj->pdb->optimalCfgs);

  //
  // open optimalStats file if necessary
  //
  if (!optimalStatsFP) {
    obj->composeFilename(str, "optimalStats");
    optimalStatsFP = fopen(str, "w");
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
      cfgRecord *rec = obj->pdb->optimalCfgs[j];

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
      fprintf(optimalStatsFP, "best%d %d %g\n", i, obj->currentIndividual,
              bestMetric[i]);
      fprintf(optimalStatsFP, "avg%d %d %g\n", i, obj->currentIndividual, avg);
    }
    if (bestRec && i >= minMetric && i <= maxMetric) {
      sprintf(str2, "best%d.cfg.hjson", i);
      obj->composeFilename(str, str2);
      writeCfg(bestRec->cfg.get(), str);
    }
  }
  fflush(optimalStatsFP);

  //
  // print stats that go to pm.log
  //
  logPrintf("%d\n", obj->currentIndividual);
  logPrintf("  totalCfgs      %d\n", obj->pdb->totalCfgs);
  logPrintf("  optimalCfgs    %d\n", isize(obj->pdb->optimalCfgs));
  logPrintf("  feasibleCfgs   %d\n", obj->pdb->numFeasible);
  logPrintf("  evaluators     %d\n", numEvaluators);
  // was obj->freeQlen + obj->pendingQlen);

  if (obj->pdb->selectionMode == populationDB::req) {
    logPrintf("  weights: ");
    requirementGroup *group = obj->pdb->selector->currentGroup;
    for (i = 0; i < isize(group->requirements); i++) {
      logPrintf("[%d] %.3f   ", group->getReq(i)->whichMetric,
                group->getReq(i)->weight());
    }
    logPrintf("\n");
  } else if (!mdfWeightAssignment::weights.empty()) {
    logPrintf("  weights: ");
    for (i = 0; i < obj->pdb->numMetrics(); i++) {
      logPrintf("%g ", mdfWeightAssignment::weights[i]);
    }
    logPrintf("\n");
  }
  for (i = 0; i < obj->pdb->numMetrics(); i++) {
    logPrintf("  %d [%d] %.6f %-32s best = %.3f\n", obj->currentIndividual, i,
              obj->pdb->sumAdj[i] / obj->pdb->totalCfgs,
              obj->metrics.specs[i].name, bestMetric[i]);
  }

  if (obj->params.useAdaptiveMutation) {
    logPrintf("  %d mutation weights %.3f:  ", obj->currentIndividual,
              obj->computeMutationProbability(1.0));
    for (i = 0; i < isize(*obj->mutOps); i++) {
      geneticOp *op = (*obj->mutOps)[i].get();
      logPrintf("%.3f ", op->prob);
    }
    logPrintf("\n");
  }
}

void writeScatterPlots(pmObject *obj) {
  int i, k;
  FILE *fp;

  sprintf(str2, "scat%d", obj->currentIndividual);
  obj->composeFilename(str, str2);
  if (!(fp = fopen(str, "w"))) {
    logError("writeScatterPlots");
    logPrintf("  couldn't open scatter file %s\n", str);
    return;
  }

  for (int pass = 0; pass < 2; pass++) {
    for (i = 0; i < isize(obj->pdb->cfgs); i++) {
      cfgRecord *rec = obj->pdb->getCfgRec(i);
      if (pass == 0 && rec->inOptimalSet || pass == 1 && !rec->inOptimalSet) {
        fprintf(fp, "%d %d ", i, rec->cfg->id);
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

// this is possibly broken now.  it's also mostly useless anyway,
// since there's evStandalone to use.
void evaluateIndividual(pmObject *obj) {
  evaluationResult resultMsg;
  cfgRecord *rec = NULL;
  int lastCfgId = -1;

  // the record stays in the population, so evaluate a copy
  const auto evaluateCopy = [obj](const cfgRecord &rec) {
    auto cfg = std::make_unique<configuration>(*rec.cfg);
    cfg->id = rec.cfg->id;
    obj->addToEvalQueue(
        std::make_unique<cfgRecord>(std::move(cfg), obj->params.numMetrics));
  };

  while (1) {
    checkDisplay();
    if (lastCfgId != obj->params.evaluateIndividual) {
      rec = obj->pdb->getCfgRecByID(obj->params.evaluateIndividual);
      lastCfgId = obj->params.evaluateIndividual;

      if (rec) {
        printStatusMessage("Evaluating cfg %d.",
                           obj->params.evaluateIndividual);
        evaluateCopy(*rec);
      } else {
        printStatusMessage("Couldn't find cfg %d for evaluation.\n",
                           obj->params.evaluateIndividual);
      }
    }

    handleNewConnections(obj);
    handleReadyMessages(obj);

    if (rec && !obj->freeQueueEmpty()) {
      evaluateCopy(*rec);
    }

    obj->checkQueues();

    handleResultMessages(obj);
  }
}

void closeFiles(pmObject *obj) {
  if (optimalStatsFP) fclose(optimalStatsFP);
}

static int lastPrintCnt = 0;
static int lastSaveCnt = 0;
static int lastOptimalSaveCnt = 0;

void doLogging(pmObject *obj) {
  int saveInterval = obj->params.logAllOptimalSets
                         ? obj->params.optimalLogInterval
                         : isize(obj->pdb->cfgs);
  if (saveInterval < obj->params.popSize) saveInterval = obj->params.popSize;

  // first, log optimalSet
  if (obj->currentIndividual - lastOptimalSaveCnt > saveInterval) {
    lastOptimalSaveCnt = obj->currentIndividual;
    if (obj->params.logAllOptimalSets) {
      sprintf(str2, "opt%d.cfg.hjson", obj->currentIndividual);
      obj->composeFilename(str, str2);
      obj->pdb->writeOptimalSet(str);
    } else {
      obj->composeFilename(str, "optimal.cfg.hjson");
      obj->pdb->writeOptimalSet(str);
    }
    printStatusMessage("Logged optimal set.");
  }

  saveInterval = obj->params.logInterval > 0 ? obj->params.logInterval
                                             : isize(obj->pdb->cfgs);
  if (saveInterval < obj->params.popSize) saveInterval = obj->params.popSize;

  if (obj->currentIndividual - lastSaveCnt >= saveInterval && obj->pass > 0) {
    lastSaveCnt = obj->currentIndividual;
    if (obj->params.logPopulation) {
      if (obj->params.logInterval > 0) {
        // write current population to new filename
        sprintf(str2, "pop%d.cfg.hjson", obj->currentIndividual);
        obj->composeFilename(str, str2);
        obj->pdb->writePopulation(str);
      } else {
        // just write over old pop.l
        obj->composeFilename(str, "pop.cfg.hjson");
        obj->pdb->writePopulation("pop.cfg.hjson");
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

const char *cmdMsgNames[] = {"EMPTY",    "EXIT",    "NEXT_GROUP",
                             "DECIMATE", "SET_VAR", "WRITE_SETS"};

int processCmd(pmObject *obj, pmCmdMsg *msg) {
  const char *cmdName = "<BAD COMMAND!>";
  int retval = 1;
  int newSize;
  int resize = 0;
  char str[400];
  char str2[400];

  if (msg->cmd >= pmCmdMsg::EMPTY && msg->cmd <= pmCmdMsg::WRITE_SETS) {
    cmdName = cmdMsgNames[msg->cmd];
  }
  msg->str[99] = 0;  // just in case
  logPrintf("Processing command message:\n");
  logPrintf("  cmd = %d (%s)  ival = %d  dval = %.6f\n", msg->cmd, cmdName,
            msg->ival, msg->dval);
  logPrintf("  str = %s\n", msg->str);

  switch (msg->cmd) {
    case pmCmdMsg::EMPTY:
      logPrintf("Empty command\n");
      break;

    case pmCmdMsg::EXIT:
      logPrintf("Exiting after %d configurations\n", obj->currentIndividual);
      exitRequested = true;
      break;

    case pmCmdMsg::NEXT_GROUP:
      if (obj->pdb->selectionMode == populationDB::req &&
          (obj->pdb->numFeasible > 0 || msg->ival == 1)) {
        advanceToNextGroup(obj);
      } else {
        printStatusMessage("Not using RP, or no feasible cfgs and force = 0");
      }
      break;

    case pmCmdMsg::DECIMATE:
      if (msg->ival == 0) {
        // remove all non-feasible cfgs
        if (obj->pdb->numFeasible > 0) {
          newSize = obj->pdb->numFeasible;
          logPrintf("decimating non-feasible\n");
          resize = 1;
        } else {
          newSize = isize(obj->pdb->cfgs);
          resize = 0;
          logPrintf("no feasible configurations; not decimating\n");
          break;
        }
      } else if (msg->ival < 0) {
        // remove all non-optimal cfgs
        newSize = isize(obj->pdb->optimalCfgs);
        logPrintf("decimating non-optimal\n");
        resize = 1;
      } else {
        newSize = msg->ival;
        logPrintf("decimating to new size of %d\n", newSize);
        resize = 0;
      }
      obj->pdb->decimate(newSize);
      if (resize && newSize < obj->params.popSize) {
        obj->pdb->increaseSize(obj->params.popSize);
      }
      logPrintf("new max size = %d\n", obj->pdb->size());
      logPrintf("total cfgs: %d  feasible: %d  optimal: %d\n",
                isize(obj->pdb->cfgs), obj->pdb->numFeasible,
                isize(obj->pdb->optimalCfgs));
      break;

    case pmCmdMsg::WRITE_SETS:
      logPrintf("Writing sets.\n");

      sprintf(str, "pop%d.cfg.hjson", obj->currentIndividual);
      obj->composeFilename(str2, str);
      obj->pdb->writePopulation(str2);

      sprintf(str, "optimal%d.cfg.hjson", obj->currentIndividual);
      obj->composeFilename(str2, str);
      obj->pdb->writeOptimalSet(str2);

      sprintf(str, "feasible%d.cfg.hjson", obj->currentIndividual);
      obj->composeFilename(str2, str);
      obj->pdb->writeFeasibleSet(str2);

      writeScatterPlots(obj);

      break;

    case pmCmdMsg::SET_VAR:
      if (!strcmp(msg->str, "runTime")) {
        obj->params.runTime = (double)msg->ival;
        logPrintf("  set runTime to %.1f\n", obj->params.runTime);
      } else if (!strcmp(msg->str, "runLimit")) {
        runLimit = msg->ival;
        logPrintf("  set runLimit to %d\n", runLimit);
      } else if (!strcmp(msg->str, "minLimit")) {
        minLimit = msg->ival;
        logPrintf("  set minLimit to %d\n", minLimit);
      } else if (!strcmp(msg->str, "advLimit")) {
        advLimit = msg->ival;
        logPrintf("  set advLimit to %d\n", advLimit);
      } else if (!strcmp(msg->str, "maxMutationP")) {
        if (msg->dval >= 0 && msg->dval <= 1) {
          logPrintf("  setting max mutation probability to %.3f (was %.3f)\n",
                    msg->dval, obj->params.maxMutationP);
          obj->params.maxMutationP = msg->dval;
          obj->initializeProbabilityTable();
        }
      } else {
        logPrintf("*** Unknown or unsupported variable %s\n", msg->str);
      }
      break;

    default:
      logPrintf("*** Bad command %d!\n", msg->cmd);
  }

  return retval;
}

void pmMainLoop(pmObject *obj, int argc, char *argv[]) {
  double startTime;
  int minFeasible;

  if (!obj->params.saveAndQuitAfterCreation) {
    if (obj->params.useDisplay) {
      initDisplay(argc, argv, obj, argv[1]);
      checkDisplay();
    }
    initComm();
    initializeActiveMetrics(obj);
  }

  logPrintf("p-file: %s\n", argv[1]);

  minFeasible = obj->params.popSize / 10;

  if (!obj->params.readPopulation) {
    printStatusMessage("Generating initial population.");
    generatePopulation(&obj->embryos, obj->params.initPopSize,
                       &obj->initialPopulation, obj->filters.get(),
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

  startTime = getSecs();
  resetTimer();

  if (obj->params.advLimit < 0) {
    advLimit = 100 * obj->params.popSize;
    if (advLimit > 10000) advLimit = 10000;
  } else
    advLimit = obj->params.advLimit;
  if (obj->params.minLimit < 0) {
    minLimit = 20 * obj->params.popSize;
    if (minLimit > 2000) minLimit = 2000;
  } else
    minLimit = obj->params.minLimit;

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
    pmMessageIdle(0.0);
    if (handleMessages(obj) && obj->pass == 0 || obj->pass == 2
        /*|| (obj->pass == 0 && obj->evalQueueEmpty())*/) {
      // timeout occurred; go ahead and start next pass.
      printStatusMessage("Pass %d timed out.", obj->pass);
      obj->pass++;
      if (obj->pass == 3) break;
      printStatusMessage("Decimating.\n");
      obj->pdb->decimate(obj->params.popSize);
      obj->lastImprovement = obj->currentIndividual;
      if (obj->params.saveAfterDecimation) {
        logPrintf("Wrote init.l\n");
        obj->composeFilename(str, "init.cfg.hjson");
        obj->pdb->writePopulation(str);
      }
      writeScatterPlots(obj);
    }
    pmMessageIdle(0.01);
    doLogging(obj);

    if (lastReqAdvance < 0 && obj->pdb->numFeasible > 0) {
      if (obj->pdb->selectionMode == populationDB::req) {
        logPrintf("first feasible cfg for group %d: [%d]\n",
                  obj->pdb->selector->currentIndex, obj->currentIndividual);
        sprintf(str2, "firstFeasible%d.cfg.hjson",
                obj->pdb->selector->currentIndex);
      } else {
        logPrintf("first feasible cfg: [%d]\n", obj->currentIndividual);
        sprintf(str2, "firstFeasible.cfg.hjson");
        if (isize(obj->pdb->cfgs) > obj->params.popSize) {
          obj->pdb->decimate(obj->params.popSize);
        }
      }
      obj->composeFilename(str, str2);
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

    if (obj->pass > 0 && obj->pdb->selectionMode == populationDB::req &&
        obj->pdb->selector->currentIndex <
            isize(obj->pdb->selector->groups) - 1 &&
        ((obj->pdb->numFeasible >= minFeasible &&
          (timeSinceLast > minLimit ||
           isize(obj->pdb->optimalCfgs) > isize(obj->pdb->cfgs) * 0.5)) ||
         (obj->pdb->numFeasible > 0 && timeSinceLast > advLimit))) {
      if (obj->pdb->numFeasible < minFeasible) {
        logPrintf("too long at current requirement group: %d configurations\n",
                  100 * obj->pdb->size());
      }

      advanceToNextGroup(obj);
    }
    // the next requirement group may just have set a new limit
    if (exitRequested) runLimit = obj->currentIndividual - 1;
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

    if (getSecs() - startTime > obj->params.runTime * 3600) {
      printStatusMessage("Reached time limit.");
      break;
    }
  }

  sendKillMessage();

  logPrintf("Generated %d configurations, max = %d\n", obj->currentIndividual,
            obj->params.maxIndividuals);

  logPrintf("Done.\n");
  logPrintf("Individuals: %d\n", obj->currentIndividual);
  logPrintf("time: %.0f secs\n", getSecs());

  writeFitness(obj);
  writeScatterPlots(obj);
  closeFiles(obj);
  obj->composeFilename(str, "final.cfg.hjson");
  obj->pdb->writePopulation(str);

  obj->composeFilename(str, "finalOpt.cfg.hjson");
  obj->pdb->writeOptimalSet(str);
  closeLogFile();
}
