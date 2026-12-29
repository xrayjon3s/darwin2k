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
//   $Id: pmutil.cxx,v 1.14 2003/03/15 19:28:52 xrayjones Exp $
//
// Change history:
//   $Log: pmutil.cxx,v $
//   Revision 1.14  2003/03/15 19:28:52  xrayjones
//   Preparing for new release
//
//   Revision 1.13  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <containers.h>
#include <configuration.h>
#include <genOps.h>
#include <pdb.h>
#include <cfgFilter.h>
#include <synDB.h>
#include <df.h>
#include <req.h>
#include <pm.h>

int debugID = 1973;
int mutationsApplied = 0;
static int cfgIdCounter = 0;
static char outputBuf[1000];

int getNextCfgId(void) { return cfgIdCounter++; }

void setCfgId(int newId) { cfgIdCounter = newId; }

pmObject::pmObject(void) {
  pass = 0;
  currentIndividual = 0;
  lastImprovement = 0;
  pdb = NULL;
  filters = new std::vector<pmComponent *>;
  embryos = new std::vector<configuration *>;
  mutOps = new std::vector<geneticOp *>;
  evalQ = evalQTail = NULL;
  pendingQ = pendingQTail = NULL;
  freeQ = freeQTail = NULL;
  freeQlen = pendingQlen = evalQlen = 0;
  compDB = NULL;
  initialPopulation = NULL;
  outputDir[0] = 0;
}

pmObject::~pmObject(void) {
  int i;

  freeQueues();
  if (pdb) delete pdb;

  if (filters) {
    for (i = 0; i < isize(*filters); i++) {
      delete (cfgFilter *)((*filters)[i]);
    }
  }

  if (mutOps) {
    for (i = 0; i < isize(*mutOps); i++) {
      delete (*mutOps)[i];
    }
    delete mutOps;
  }

  if (xover) delete xover;
  if (paramXover) delete paramXover;
  if (cpXover) delete cpXover;
  if (initialPopulation) delete initialPopulation;

  for (i = 0; i < isize(*embryos); i++) {
    delete (*embryos)[i];
  }
  delete embryos;
}

int pmObject::composeFilename(char fullName[], const char *relativeName,
                              int maxLen) {
  if (maxLen >= 0 && (strlen(relativeName) + strlen(outputDir) + 2) > maxLen) {
    logError("pmObject::composeOutputFilename");
    logPrintf("  path + output name is too long:\n");
    logPrintf("  outputDir = %s\n", outputDir);
    logPrintf("  relativeName = %s\n", relativeName);
    logPrintf("  maxLen = %d\n", maxLen);
    return 0;
  }

  if (outputDir[0]) {
    sprintf(fullName, "%s/%s", outputDir, relativeName);
  } else {
    strcpy(fullName, relativeName);
  }

  return 1;
}

double pmObject::computeMutationProbability(double alpha) {
  double p = 1.0;

  for (int i = 0; i < isize(*mutOps); i++) {
    p *= 1.0 - alpha * getOp(i)->prob;
  }

  p = 1.0 - p;
  if (p < 0.0)
    p = 0;
  else if (p > 1.0)
    p = 1.0;
  return p;
}

void pmObject::fillProbabilityTable(double amin, double amax) {
  double scale = (PM_PTAB_SIZE - 1) / (params.maxMutationP - minMutationP);
  double amid = (amin + amax) / 2.0;

  double p = computeMutationProbability(amid);
  int idx = (int)((p - minMutationP) * scale);

  if (idx < PM_PTAB_SIZE) {
    if (ptab[idx] >= 0)
      return;
    else
      ptab[idx] = amid;
    fillProbabilityTable(amid, amax);
  }
  fillProbabilityTable(amin, amid);
}

void pmObject::initializeProbabilityTable(void) {
  int i;
  for (i = 0; i < PM_PTAB_SIZE; i++) {
    ptab[i] = -1;
  }

  for (i = 0; i < isize(*mutOps); i++) {
    geneticOp *op = getOp(i);
    op->prob = op->baseProb;
  }

  minMutationP = computeMutationProbability(1.0);
  if (minMutationP < 1e-6) minMutationP = 0.001;

  logPrintf("minMutationP: %.3f\n", minMutationP);

  double amax = params.maxMutationP / minMutationP;
  for (; computeMutationProbability(amax) < params.maxMutationP; amax *= 2)
    ;
  ptab[0] = 1.0;
  fillProbabilityTable(1.0, amax);
}

double pmObject::computeAlpha(double desiredPMutation) {
  int idx;

  idx = (int)((PM_PTAB_SIZE - 1) * (desiredPMutation - minMutationP) /
                  (params.maxMutationP - minMutationP) +
              0.5);
  if (idx < 0)
    idx = 0;
  else if (idx >= PM_PTAB_SIZE) {
    idx = PM_PTAB_SIZE - 1;
    return params.maxMutationP;
  }

  return ptab[idx];
}

void pmObject::updateOperatorProbabilities(void) {
  xover->prob = params.xoverRate;
  paramXover->prob = params.paramXoverRate;
  cpXover->prob = params.cpXoverRate;

  for (int i = 0; i < isize(*mutOps); i++) {
    geneticOp *op = (*mutOps)[i];

    if (IS_OF_TYPE(op, deletionOp, 0)) {
      op->prob = op->baseProb = params.deletionRate;
    } else if (IS_OF_TYPE(op, insertionOp, 0)) {
      op->prob = op->baseProb = params.insertionRate;
    } else if (IS_OF_TYPE(op, moduleReplacementOp, 0)) {
      op->prob = op->baseProb = params.replacementRate;
    } else if (IS_OF_TYPE(op, paramMutationOp, 0)) {
      op->prob = op->baseProb = params.paramMutationRate;
    } else if (IS_OF_TYPE(op, attachmentMutationOp, 0)) {
      op->prob = op->baseProb = params.attMutationRate;
    } else if (IS_OF_TYPE(op, permutationOp, 0)) {
      op->prob = op->baseProb = params.permutationRate;
    }
  }
  initializeProbabilityTable();
}

void pmObject::updateMutationWeights(void) {
  double tc = params.popSize * params.adaptiveMutationTimeConstant;
  double t = currentIndividual - lastImprovement;

  double desiredP = exp(t / tc) * minMutationP;
  double scale = computeAlpha(desiredP);

  for (int i = 0; i < isize(*mutOps); i++) {
    geneticOp *op = (*mutOps)[i];
    op->prob = op->baseProb * scale;
  }
}

void pmObject::freeQueues(void) {
  cfgRecord *temp;
  while ((temp = removeEvalHead())) {
    delete temp;
  }

  while ((temp = removePendingHead())) {
    delete temp;
  }

  freeEvaluator *temp2;
  while ((temp2 = removeFreeHead())) {
    delete temp2;
  }
}

void pmObject::addToEvalQueue(cfgRecord *rec) {
  if (!evalQ) evalQ = rec;
  if (evalQTail) evalQTail->next = rec;
  evalQTail = rec;
  rec->next = NULL;
  evalQlen++;
}

void pmObject::addToEvalQueueHead(cfgRecord *rec) {
  if (!evalQ) {
    evalQTail = rec;
  }
  rec->next = evalQ;
  evalQ = rec;
  evalQlen++;
}

cfgRecord *pmObject::removeEvalHead(void) {
  if (!evalQ) return NULL;

  cfgRecord *rec = evalQ;
  evalQ = evalQ->next;
  if (evalQ == NULL) evalQTail = NULL;
  evalQlen--;
  return rec;
}

void pmObject::addToPendingQueue(cfgRecord *rec) {
  if (!pendingQ) pendingQ = rec;
  if (pendingQTail) pendingQTail->next = rec;
  pendingQTail = rec;
  rec->next = NULL;
  pendingQlen++;
  // logPrintf("addToPendingQueue: id = %d\n", rec->cfg->id);
}

cfgRecord *pmObject::removePendingHead(void) {
  if (!pendingQ) return NULL;

  cfgRecord *rec = pendingQ;
  pendingQ = pendingQ->next;
  if (pendingQ == NULL) pendingQTail = NULL;
  pendingQlen--;
  return rec;
}

//////////////////////////////////////////////////////////////////////
//
// cfgRecord *pmObject::removeFromPendingQueue(int id) - searches
//   though pendingQ and removes (and returns) the configuration
//   with the specified ID, or NULL if it was not found.
//
//////////////////////////////////////////////////////////////////////

cfgRecord *pmObject::removeFromPendingQueue(int id) {
  if (!pendingQ) return NULL;
  if (pendingQ->cfg->id == id) return removePendingHead();

  cfgRecord *prev = pendingQ;
  cfgRecord *current = prev->next;

  while (current && current->cfg->id != id) {
    prev = current;
    current = current->next;
  }

  if (current) {
    prev->next = current->next;
    if (pendingQTail == current) pendingQTail = prev;
    current->next = NULL;
    pendingQlen--;
  } else {
    logPrintf("Couldn't find cfg %d in pendingQ.\n", id);
    current = pendingQ;
    while (current) {
      logPrintf("(id: %d) ", current->cfg->id);
      current = current->next;
    }
    logPrintf("\n");
  }

  return current;
}

//////////////////////////////////////////////////////////////////////
//
// void pmObject::addToFreeQueue(freeEvaluator *rec) - adds rec to
//   the tail of the free evaluator queue.
//
//////////////////////////////////////////////////////////////////////
void pmObject::addToFreeQueue(freeEvaluator *rec) {
  if (!freeQ) freeQ = rec;
  if (freeQTail) freeQTail->next = rec;
  freeQTail = rec;
  rec->next = NULL;
  freeQlen++;
}

//////////////////////////////////////////////////////////////////////
//
// freeEvaluator *pmObject::removeFreeHead(void) - removes and returns
//   the head of the free evaluator queue.
//
//////////////////////////////////////////////////////////////////////
freeEvaluator *pmObject::removeFreeHead(void) {
  if (!freeQ) return NULL;

  freeEvaluator *rec = freeQ;
  freeQ = freeQ->next;
  if (freeQ == NULL) freeQTail = NULL;

  freeQlen--;

  return rec;
}

void pmObject::generateOffspring(void) {
  int i, j;
  int successful = 0;
  std::vector<configuration *> parents, offspring;
  configuration *cfg1, *cfg2;
  cfgRecord *parent1, *parent2;
  int parentID1 = -1, parentID2 = -1;

  if (pass == 0) return;

  for (i = 0; i < 10 && !successful; i++) {
    parents.clear();
    offspring.clear();

    double p = drand48();
    if (p <= xover->prob + paramXover->prob + cpXover->prob) {
      // generate new offspring through crossover
      parent1 = pdb->chooseGoodCfg();
      parent2 = pdb->chooseRandomCfg();
      cfg1 = parent1->cfg;
      cfg2 = parent2->cfg;
      parentID1 = cfg1->id;
      parentID2 = cfg2->id;
      parents.push_back(cfg1);
      parents.push_back(cfg2);
      if (cpXover->prob > 0 &&
          (parent1->inOptimalSet && parent2->inOptimalSet ||
           parent1->inOptimalSet && parent1->feasible ||
           parent2->inOptimalSet && parent2->feasible || p < cpXover->prob)) {
        if (params.doSubgraphFixing && parent1->feasible && parent2->feasible) {
          cpXover->fixSubgraphs = lrand48() & 1;
        }
        cpXover->apply(&parents, &offspring);
        cpXover->fixSubgraphs = 0;
#if 0
	for (j = 0; j < offspring.n; j++) {
	  configuration *child = (configuration *)(offspring.list[j]);
	  if (lrand48() & 1) {
	    resetAttachmentFlags(child, SUBP);
	  }
	}
#endif
      } else if (p <= cpXover->prob + xover->prob) {
        xover->apply(&parents, &offspring);
        if (isize(offspring) == 0) {
          cpXover->fixSubgraphs = 0;
          cpXover->apply(&parents, &offspring);
        }
      } else {
        paramXover->apply(&parents, &offspring);
      }
    } else {
      // just copy an individual, and apply a mutation
      parent1 = pdb->chooseGoodCfg();
      cfg1 = new configuration(*parent1->cfg);

      // reset attachment flags to allow some degree of topology
      // variation during final optimization stage
      resetAttachmentFlags(cfg1, SUBP);
      parent2 = NULL;
      parentID1 = parent1->cfg->id;
      parentID2 = -1;

      cfg2 = applyMutations(cfg1, mutOps, 1);
      if (cfg2) {
        offspring.push_back(cfg2);
      }
      delete cfg1;
    }

    // apply mutation to offspring
    for (j = 0; j < isize(offspring); j++) {
      cfg1 = offspring[j];
      cfg2 = applyMutations(cfg1, mutOps);

      // if mutations were successful, delete old cfg; otherwise, use it
      if (cfg2) {
        delete cfg1;
      } else
        cfg2 = cfg1;
      if (!applyFilters(cfg2, filters)) {
        delete cfg2;
        continue;
      }

      // create a record for cfg2
      cfgRecord *rec = new cfgRecord(cfg2, params.numMetrics);
      rec->parentID1 = parentID1;
      rec->parentID2 = parentID2;

      // see if the cfg has already been created.  if so, add it
      // to the population now.

      if (pdb->weightByInstance) {
        // if the cfg is already in the hash table, it's no problem since
        // we're allowing multiple instances

        if (pdb->inHash(rec)) {
          // add to population and move to next offspring
          successful = 1;
          if (pdb->addCfg(rec)) {
            delete rec;
          }
        } else {
          // add to evaluation queue
          rec->cfg->id = getNextCfgId();
          successful = 1;
          addToEvalQueue(rec);
        }
      } else {
        // we should try to generate a new cfg that's not already in the
        // population
        int cnt = 0;

        if (pdb->preventDuplicates) {
          for (cnt = 0; cnt < 10 && pdb->inHash(rec); cnt++) {
            cfg2 = applyMutations(rec->cfg, mutOps, 1);
            if (cfg2) {
              if (applyFilters(cfg2, filters)) {
                // cfg2 passed filters; delete rec->cfg and use cfg2 instead
                delete rec->cfg;
                rec->cfg = cfg2;
              } else {
                // cfg2 failed filters, so delete it and try another mutation
                delete cfg2;
              }
            }
          }
        }
        // finished the loop; if cnt < 10 then rec wasn't in the hash
        // table, so add it to the eval queue

        if (!pdb->preventDuplicates || cnt < 10) {
          rec->cfg->id = getNextCfgId();
          successful = 1;
          addToEvalQueue(rec);
        } else {
          // couldn't generate a cfg not already in the population.  delete
          // rec (and its cfg)
          delete rec;
        }
      }
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
// void pmObject::addToPopulation(cfgRecord *rec)
//
//////////////////////////////////////////////////////////////////////
void pmObject::addToPopulation(cfgRecord *rec) {
  int i;

  if (pdb->size() == isize(*pdb->cfgs) &&
      isize(*pdb->optimalCfgs) > pdb->size() * 0.9) {
    // optimal set size is as big as the population, so go ahead and
    // make more room.
    logPrintf("optimal set approaching size of population: %d vs %d\n",
              isize(*pdb->optimalCfgs), pdb->size());
    pdb->increaseSize((int)(isize(*pdb->cfgs) * 1.1 + 0.5));
  }

  // first, make new room in the population if it's full
  for (i = 0; i < isize(*pdb->cfgs) && isize(*pdb->cfgs) >= pdb->size(); i++) {
    cfgRecord *bad = pdb->chooseBadCfg();
    if (bad->inOptimalSet) {
      // logPrintf("chooseBadCfg() returned cfg in optimal set.\n");
      continue;
    }
    pdb->removeCfg(bad);
    delete bad;
  }

  if (i == isize(*pdb->cfgs) && isize(*pdb->cfgs) >= pdb->size()) {
    // couldn't find a bad cfg that wasn't in the optimal set, so
    // step through population until a non-optimal cfg is found
    for (i = 0; i < isize(*pdb->cfgs) && isize(*pdb->cfgs) >= pdb->size();
         i++) {
      cfgRecord *bad = pdb->getCfgRec(i);
      if (bad->inOptimalSet) continue;
      pdb->removeCfg(bad);
      delete bad;
    }
  }

  if (pdb->addCfg(rec)) {
    delete rec;
  }
  if (pdb->lastAddedCfgWasBetter) lastImprovement = currentIndividual;
  if (params.useAdaptiveMutation) updateMutationWeights();
  currentIndividual++;

  if (pass == 0) {
    // see if there are any initial designs left to evaluate.
    // if not, move to next pass
    if (evalQueueEmpty() && pendingQueueEmpty()) {
      logPrintf("Starting pass 1.\n");
      fflush(stdout);
      pass = 1;
      pdb->decimate(params.popSize);
      if (params.saveAfterDecimation) {
        logPrintf("Wrote init.l\n");
        if (composeFilename(outputBuf, "init.l")) {
          pdb->writePopulation(outputBuf);
        } else {
          logWarning("pmObject::addToPopulation");
          logPrintf("  writing init.l to current directory\n");
          pdb->writePopulation("init.l");
        }
      }
      writeScatterPlots(this);
      lastImprovement = currentIndividual;
    }
  }

  if (pass == 1) {
    if (evalQueueEmpty()) generateOffspring();

    while (!evalQueueEmpty() && !freeQueueEmpty()) {
      // there are cfgs to evaluate, and evaluators waiting, so
      // send cfgs off for evaluation
      cfgRecord *rec = removeEvalHead();
      freeEvaluator *eval = removeFreeHead();

      rec->evalName = new char[strlen(eval->moduleName) + 1];
      strcpy(rec->evalName, eval->moduleName);
      addToPendingQueue(rec);
      sendCfg(rec->cfg, eval->moduleName);
      delete eval;
    }
  }
}

void pmObject::checkQueues(void) {
  int i;

  while (!evalQueueEmpty() && !freeQueueEmpty()) {
    freeEvaluator *eval = removeFreeHead();

    // send 1 cfgs to evalutor if possible
    for (i = 0; i < 1 && !evalQueueEmpty(); i++) {
      // there are cfgs to evaluate, and evaluators waiting, so
      // send cfgs off for evaluation
      cfgRecord *rec = removeEvalHead();
      if (rec) {
        rec->evalName = new char[strlen(eval->moduleName) + 1];
        strcpy(rec->evalName, eval->moduleName);
        sendCfg(rec->cfg, eval->moduleName);
        addToPendingQueue(rec);
      }
    }
    delete eval;
  }
}

//////////////////////////////////////////////////////////////////////
//
// configuration *applyMutations(configuration *cfg) - applies mutations
//   operators to cfg
//
//////////////////////////////////////////////////////////////////////
configuration *applyMutations(configuration *cfg, std::vector<geneticOp *> *ops,
                              int uniformProb) {
  configuration *cfg2;
  std::vector<configuration *> parents;
  std::vector<configuration *> offspring;
  geneticOp *op;
  int i, j;

  if (uniformProb) {
    for (i = 0; i < isize(*ops); i++) {
      parents.push_back(cfg);
      j = lrand48() % isize(*ops);
      op = (*ops)[j];
      op->apply(&parents, &offspring);
      if (isize(offspring) > 0) {
        cfg2 = offspring[0];
        parents.clear();
        return cfg2;
      }
      parents.clear();
    }
    return NULL;
  }

  parents.push_back(cfg);
  cfg2 = NULL;

  for (i = 0; i < isize(*ops); i++) {
    // apply op
    op = (*ops)[i];
    if (drand48() <= op->prob) op->apply(&parents, &offspring);

    if (isize(offspring) > 0) {
      if (cfg2) delete cfg2;
      cfg2 = offspring[0];

      mutationsApplied++;
      // cfg2 now has the most recent cfg

      offspring.clear();
      parents.clear();
      parents.push_back(cfg2);
    }
  }
  parents.clear();

  return cfg2;
}

void randomizeParameters(std::vector<param *> *params, int uniform = 0) {
  int i;

  for (i = 0; i < isize(*params); i++) {
    param *p = (*params)[i];

    if (p->constFlag == VAR) {
      if (uniform) {
        p->randomize();
      } else {
        int modification = (lrand48() & 3) - 2;
        if (modification >= 0) modification++;

        int max = (1 << p->bits) - 1;
        if (p->ival + modification > max)
          p->ival = max;
        else if ((long)(p->ival) + modification < 0)
          p->ival = 0;
        else
          p->ival += modification;

        p->ival &= ~(~0UL << p->bits);
        p->computeVal();
      }
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
//  int generatePopulation(std::vector<configuration *> *embryos, int size,
//  std::vector<configuration *> *newCfgs,
//			   std::vector<pmComponent *> *filters)
//
//////////////////////////////////////////////////////////////////////
int generatePopulation(std::vector<configuration *> *embryos, int size,
                       std::vector<configuration *> *newCfgs,
                       std::vector<pmComponent *> *filters, int timeout) {
  int numPasses;
  int cnt = 0, num;
  int i, j, whichPass, idx = 0;
  configuration *cfg1, *cfg2;
  std::vector<configuration *> parents;
  std::vector<configuration *> offspring;
  std::vector<configuration *> initialCfgs;
  std::vector<configuration *> *cfgs = &initialCfgs;

  crossoverOp xover(0.5);
  std::vector<geneticOp *> ops;
  ops.push_back(new paramMutationOp(0.5));
  ops.push_back(new attachmentMutationOp(0.5));
  ops.push_back(new permutationOp(0.5));

  if (theModuleDB.numLinks() > 0 || theModuleDB.numJoints() > 0 ||
      theModuleDB.numTools() > 0 || theModuleDB.numBases() > 0) {
    ops.push_back(new insertionOp(0.5));
    ops.push_back(new moduleReplacementOp(0.5));
  }

  if (filters)
    numPasses = 2;
  else
    numPasses = 1;

  if (size <= 0) {
    logPrintf("bad population size: %d\n", size);
    return 0;
  } else if (isize(*embryos) <= 0) {
    logPrintf("no embryos.\n");
    return 0;
  }

  // first, copy embryos
  for (i = 0; i < isize(*embryos) && i < size; i++) {
    cfg1 = new configuration(*(*embryos)[i]);
    initialCfgs.push_back(cfg1);
    if (applyFilters(cfg1, filters)) {
      newCfgs->push_back(cfg1);
    }
  }

  //
  // generate a bunch of designs
  //   pass = 0: don't worry about filtering when creating configurations
  //   pass = 1: filter designs as they're created
  // note that filtering does occur between pass 0 and 1 so that during
  // pass one, only valid configurations are in newCfgs
  //

  for (whichPass = 0; whichPass < numPasses; whichPass++) {
    num = (whichPass == 0) ? size / 10 : size;
    if (whichPass == 1) cfgs = newCfgs;
    logPrintf("starting pass %d; %d configurations\n", whichPass,
              isize(*newCfgs));

    while (isize(*newCfgs) < num || (cnt > timeout && isize(*newCfgs) < 2)) {
      cnt++;
      if (!(cnt % 100)) {
        logPrintf("[%d:%d] ", cnt, isize(*newCfgs));
        fflush(stdout);
      }
      offspring.clear();
      parents.clear();

      // generate new configuration(s)
      if (lrand48() & 1) {
        //  half the time, use crossover to create new configuration
        cfg1 = (*cfgs)[lrand48() % isize(*cfgs)];
        cfg2 = (*cfgs)[lrand48() % isize(*cfgs)];
        parents.push_back(cfg1);
        parents.push_back(cfg2);
        xover.apply(&parents, &offspring);
      } else {
        cfg1 = new configuration(*(*cfgs)[lrand48() % isize(*cfgs)]);
        offspring.push_back(cfg1);
      }

      // apply mutation to offspring and try to add to newCfgs
      for (i = 0; i < isize(offspring); i++) {
        cfg1 = offspring[i];

        cfg2 = applyMutations(offspring[i], &ops);

        // if mutations were successful, delete old cfg; otherwise, use it
        if (cfg2)
          delete cfg1;
        else
          cfg2 = cfg1;

        for (j = 0; j < cfg2->numPrototypes(); j++) {
          randomizeParameters(cfg2->getPrototype(j)->params, 1);
        }

        if (cfg2->taskParams) {
          randomizeParameters(cfg2->taskParams, 1);
        }

        if (whichPass == 1) {
          // perform filtering
          if (isize(*cfgs) < size && applyFilters(cfg2, filters)) {
            cfg2->id = getNextCfgId();
            cfgs->push_back(cfg2);
          } else
            delete cfg2;  // didn't pass filters
        } else {
          if (applyFilters(cfg2, filters)) {
            // passed filtering, so add to newCfgs
            newCfgs->push_back(cfg2);
            logPrintf("+");
          }
          cfg2->id = getNextCfgId();

          if (isize(*cfgs) < size) {
            // just add the cfg
            cfgs->push_back(cfg2);
          } else {
            // get rid of the oldest cfg that doesn't pass filtering--treat
            // cfgs->list as a circular queue.
            cfg1 = (*cfgs)[idx];

            while (applyFilters(cfg1, filters)) {
              // look for a cfg that doesn't pass filtering
              idx = (idx + 1) % isize(*cfgs);
              if (idx >= isize(*cfgs)) idx -= isize(*cfgs);
              cfg1 = (*cfgs)[idx];
            }
            delete cfg1;
            (*cfgs)[idx] = cfg2;
            idx = (idx + 1) % isize(*cfgs);
          }
        }
      }
    }

    //
    // either the population is full, or we've hit the timeout.  next,
    // do filtering
    //
    logPrintf("\nbefore filtering: %d\n", isize(*cfgs));
    logPrintf("already passed filtering: %d\n", isize(*newCfgs));
    if (whichPass == 0 && filters) {
      for (i = 0; i < isize(initialCfgs); i++) {
        cfg1 = initialCfgs[i];

        if (!applyFilters(cfg1, filters)) {
          // delete the configuration
          delete cfg1;
        }
      }
    }

    if (isize(*newCfgs) <= 0) {
      logPrintf("Couldn't generate any cfgs which pass filtering.\n");
      return 0;
    }
    logPrintf("after pass %d: %d configurations\n", whichPass, isize(*newCfgs));
  }

  logPrintf("generated %d configurations, %d desired.\n", isize(*newCfgs),
            size);

  mutationsApplied = 0;

  return 1;
}

void pmObject::fillFromCurrentPopulation(void) {
  cfgRecord *parent1, *parent2;
  configuration *cfg1, *cfg2;
  int parentID1;
  int parentID2;
  std::vector<configuration *> parents;
  std::vector<configuration *> offspring;
  std::vector<geneticOp *> ops;
  int i;

  ops.push_back(new paramMutationOp(0.5));
  ops.push_back(new attachmentMutationOp(0.5));
  ops.push_back(new insertionOp(0.5));
  ops.push_back(new moduleReplacementOp(0.5));
  ops.push_back(new deletionOp(0.5));
  ops.push_back(new permutationOp(0.5));

  if (pdb->size() > params.popSize &&
      isize(*pdb->optimalCfgs) < params.popSize) {
    // population was enlarged; we can shrink it back to the desired
    // size.

    pdb->decimate(params.popSize);
  }

  for (i = 0; i < isize(*pdb->cfgs); i++) {
    resetAttachmentFlags(pdb->getCfg(i), SUBP);
  }

  // first, we need to re-evaluate the feasible cfgs in the population, since
  // there are new metrics that weren't measured before.  infeasible cfgs
  // will get deleted from the population by
  // populationDB::nextRequirementGroup
  for (i = 0; i < isize(*pdb->cfgs); i++) {
    cfgRecord *rec = pdb->getCfgRec(i);
    if (rec->feasible == 0) continue;
    cfg1 = rec->cfg;
    cfg2 = new configuration(*cfg1);
    cfg2->id = getNextCfgId();
    rec = new cfgRecord(cfg2, params.numMetrics);
    rec->feasible = 0;
    rec->parentID1 = cfg1->id;
    rec->parentID2 = -1;
    addToEvalQueue(rec);

    if (cfg1->taskParams) {
      // make another copy, with varied task params
      cfg2 = new configuration(*cfg1);
      randomizeParameters(cfg2->taskParams);
      cfg2->id = getNextCfgId();
      cfgRecord *rec = new cfgRecord(cfg2, params.numMetrics);
      rec->feasible = 0;
      rec->parentID1 = cfg1->id;
      rec->parentID2 = -1;
      addToEvalQueue(rec);
    }
  }

  if (params.fillAtStartOfGroup) {
    for (; i < pdb->size(); i++) {
      parents.clear();
      offspring.clear();

      parent1 = pdb->chooseGoodCfg();
      cfg1 = parent1->cfg;
      parentID1 = cfg1->id;

      if (params.reuseEmbryos && (lrand48() & 1 == 1)) {
        int whichEmbryo = lrand48() % isize(*embryos);
        cfg2 = (*embryos)[whichEmbryo];
      } else {
        parent2 = pdb->chooseRandomCfg();
        cfg2 = parent2->cfg;
      }
      parentID2 = cfg2->id;

      parents.push_back(cfg1);
      parents.push_back(cfg2);

      cpXover->fixSubgraphs = 0;
      cpXover->apply(&parents, &offspring);

      // apply mutation to offspring and try to add to newCfgs
      for (int j = 0; j < isize(offspring); j++) {
        cfg1 = offspring[j];

        cfg2 = applyMutations(offspring[j], &ops);

        // if mutations were successful, delete old cfg; otherwise, use it
        if (cfg2)
          delete cfg1;
        else
          cfg2 = cfg1;

        for (int k = 0; k < cfg2->numPrototypes(); k++) {
          randomizeParameters(cfg2->getPrototype(j)->params);
        }

        if (cfg2->taskParams) {
          randomizeParameters(cfg2->taskParams);
        }

        if (applyFilters(cfg2, filters)) {
          // create a record for cfg2
          cfgRecord *rec = new cfgRecord(cfg2, params.numMetrics);
          rec->parentID1 = parentID1;
          rec->parentID2 = parentID2;

          if (pdb->weightByInstance) {
            if (pdb->inHash(rec)) {
              if (pdb->addCfg(rec))
                delete rec;
              else
                cfg2->id = getNextCfgId();
            } else {
              // add to evaluation queue
              cfg2->id = getNextCfgId();
              addToEvalQueue(rec);
            }
          } else {
            // we should try to generate a new cfg that's not already in the
            // population
            int cnt;

            for (cnt = 0; cnt < 10 && pdb->inHash(rec); cnt++) {
              cfg2 = applyMutations(rec->cfg, &ops, 1);
              if (cfg2) {
                if (applyFilters(cfg2, filters)) {
                  // cfg2 passed filters; delete rec->cfg and use cfg2 instead
                  delete rec->cfg;
                  rec->cfg = cfg2;
                } else
                  delete cfg2;
              }
            }

            if (cnt < 10) {
              rec->cfg->id = getNextCfgId();
              addToEvalQueue(rec);
            } else
              delete rec;
          }
        } else
          delete cfg2;  // didn't pass filters
      }
    }

    for (i = 0; i < 6; i++) {
      delete ops[i];
    }
  }
}

int initializePMDB(void) {
  int retval = 1;

  ADD_DB_TYPE(pmComponent, dofFilter, NULL);
  ADD_DB_TYPE(pmComponent, endPointFilter, NULL);
  ADD_DB_TYPE(pmComponent, moduleRedundancyFilter, NULL);

  if (!retval) {
    logError("initializePMDB");
    logPrintf("  initializeUserPMDB returned 0.\n");
  }

  return retval;
}
