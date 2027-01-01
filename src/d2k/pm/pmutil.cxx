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
#include <ddRandom.h>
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
  filters = std::make_unique<std::vector<std::unique_ptr<pmComponent>>>();
  mutOps = std::make_unique<std::vector<std::unique_ptr<geneticOp>>>();
  outputDir[0] = 0;
}

pmObject::~pmObject(void) = default;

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
    geneticOp *op = (*mutOps)[i].get();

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
    geneticOp *op = (*mutOps)[i].get();
    op->prob = op->baseProb * scale;
  }
}

namespace {

/// removes and returns the first entry of a queue, or NULL if it is empty
std::unique_ptr<cfgRecord> popFront(
    std::deque<std::unique_ptr<cfgRecord>> &queue) {
  if (queue.empty()) return NULL;
  std::unique_ptr<cfgRecord> entry = std::move(queue.front());
  queue.pop_front();
  return entry;
}

}  // namespace

void pmObject::addToEvalQueue(std::unique_ptr<cfgRecord> rec) {
  evalQ.push_back(std::move(rec));
}

void pmObject::addToEvalQueueHead(std::unique_ptr<cfgRecord> rec) {
  evalQ.push_front(std::move(rec));
}

std::unique_ptr<cfgRecord> pmObject::removeEvalHead(void) {
  return popFront(evalQ);
}

void pmObject::addToPendingQueue(std::unique_ptr<cfgRecord> rec) {
  pendingQ.push_back(std::move(rec));
}

std::unique_ptr<cfgRecord> pmObject::removePendingHead(void) {
  return popFront(pendingQ);
}

//////////////////////////////////////////////////////////////////////
//
// std::unique_ptr<cfgRecord> pmObject::removeFromPendingQueue(int id) -
// searches
//   though pendingQ and removes (and returns) the configuration
//   with the specified ID, or NULL if it was not found.
//
//////////////////////////////////////////////////////////////////////

std::unique_ptr<cfgRecord> pmObject::removeFromPendingQueue(int id) {
  const auto it = std::find_if(pendingQ.begin(), pendingQ.end(),
                               [id](const std::unique_ptr<cfgRecord> &rec) {
                                 return rec->cfg->id == id;
                               });
  if (it != pendingQ.end()) {
    std::unique_ptr<cfgRecord> rec = std::move(*it);
    pendingQ.erase(it);
    return rec;
  }

  if (!pendingQ.empty()) {
    logPrintf("Couldn't find cfg %d in pendingQ.\n", id);
    for (const auto &rec : pendingQ) logPrintf("(id: %d) ", rec->cfg->id);
    logPrintf("\n");
  }
  return NULL;
}

/// adds rec to the tail of the free evaluator queue
void pmObject::addToFreeQueue(const std::string &name) {
  freeQ.push_back(name);
}

/// removes and returns the head of the free evaluator queue
void pmObject::sendToEvaluator(std::unique_ptr<cfgRecord> rec,
                               const std::string &name) {
  rec->evalName = name;
  configuration *cfg = rec->cfg.get();
  addToPendingQueue(std::move(rec));
  sendCfg(cfg, name.c_str());
}

void pmObject::sendToFreeEvaluators(void) {
  while (!evalQueueEmpty() && !freeQueueEmpty()) {
    const std::string name = freeQ.front();
    freeQ.pop_front();
    sendToEvaluator(removeEvalHead(), name);
  }
}

void pmObject::generateOffspring(void) {
  int i, j;
  int successful = 0;
  std::vector<configuration *> parents;
  std::vector<std::unique_ptr<configuration>> offspring;
  cfgRecord *parent1, *parent2;
  int parentID1 = -1, parentID2 = -1;

  if (pass == 0) return;

  for (i = 0; i < 10 && !successful; i++) {
    parents.clear();
    offspring.clear();

    double p = randomDouble();
    if (p <= xover->prob + paramXover->prob + cpXover->prob) {
      // generate new offspring through crossover
      parent1 = pdb->chooseGoodCfg();
      parent2 = pdb->chooseRandomCfg();
      parentID1 = parent1->cfg->id;
      parentID2 = parent2->cfg->id;
      parents.push_back(parent1->cfg.get());
      parents.push_back(parent2->cfg.get());
      if (cpXover->prob > 0 &&
          (parent1->inOptimalSet && parent2->inOptimalSet ||
           parent1->inOptimalSet && parent1->feasible ||
           parent2->inOptimalSet && parent2->feasible || p < cpXover->prob)) {
        if (params.doSubgraphFixing && parent1->feasible && parent2->feasible) {
          cpXover->fixSubgraphs = randomInteger() & 1;
        }
        cpXover->apply(parents, &offspring);
        cpXover->fixSubgraphs = 0;
      } else if (p <= cpXover->prob + xover->prob) {
        xover->apply(parents, &offspring);
        if (isize(offspring) == 0) {
          cpXover->fixSubgraphs = 0;
          cpXover->apply(parents, &offspring);
        }
      } else {
        paramXover->apply(parents, &offspring);
      }
    } else {
      // just copy an individual, and apply a mutation
      parent1 = pdb->chooseGoodCfg();
      configuration copy(*parent1->cfg);

      // reset attachment flags to allow some degree of topology
      // variation during final optimization stage
      resetAttachmentFlags(&copy, SUBP);
      parent2 = NULL;
      parentID1 = parent1->cfg->id;
      parentID2 = -1;

      auto mutated = applyMutations(&copy, mutOps.get(), 1);
      if (mutated) offspring.push_back(std::move(mutated));
    }

    // apply mutation to offspring
    for (j = 0; j < isize(offspring); j++) {
      std::unique_ptr<configuration> child = std::move(offspring[j]);
      if (auto mutated = applyMutations(child.get(), mutOps.get())) {
        child = std::move(mutated);
      }
      if (!applyFilters(child.get(), filters.get())) continue;

      auto rec =
          std::make_unique<cfgRecord>(std::move(child), params.numMetrics);
      rec->parentID1 = parentID1;
      rec->parentID2 = parentID2;

      // see if the cfg has already been created.  if so, add it
      // to the population now.

      if (pdb->weightByInstance) {
        // if the cfg is already in the hash table, it's no problem since
        // we're allowing multiple instances

        if (pdb->inHash(rec.get())) {
          // add to population and move to next offspring
          successful = 1;
          pdb->addCfg(std::move(rec));
        } else {
          // add to evaluation queue
          rec->cfg->id = getNextCfgId();
          successful = 1;
          addToEvalQueue(std::move(rec));
        }
      } else {
        // we should try to generate a new cfg that's not already in the
        // population
        int cnt = 0;

        if (pdb->preventDuplicates) {
          for (cnt = 0; cnt < 10 && pdb->inHash(rec.get()); cnt++) {
            auto mutated = applyMutations(rec->cfg.get(), mutOps.get(), 1);
            if (mutated && applyFilters(mutated.get(), filters.get())) {
              rec->cfg = std::move(mutated);
            }
          }
        }
        // finished the loop; if cnt < 10 then rec wasn't in the hash
        // table, so add it to the eval queue

        if (!pdb->preventDuplicates || cnt < 10) {
          rec->cfg->id = getNextCfgId();
          successful = 1;
          addToEvalQueue(std::move(rec));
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
void pmObject::addToPopulation(std::unique_ptr<cfgRecord> rec) {
  int i;

  if (pdb->size() == isize(pdb->cfgs) &&
      isize(pdb->optimalCfgs) > pdb->size() * 0.9) {
    // optimal set size is as big as the population, so go ahead and
    // make more room.
    logPrintf("optimal set approaching size of population: %d vs %d\n",
              isize(pdb->optimalCfgs), pdb->size());
    pdb->increaseSize((int)(isize(pdb->cfgs) * 1.1 + 0.5));
  }

  // first, make new room in the population if it's full
  for (i = 0; i < isize(pdb->cfgs) && isize(pdb->cfgs) >= pdb->size(); i++) {
    cfgRecord *bad = pdb->chooseBadCfg();
    if (bad->inOptimalSet) {
      // logPrintf("chooseBadCfg() returned cfg in optimal set.\n");
      continue;
    }
    pdb->removeCfg(bad);
  }

  if (i == isize(pdb->cfgs) && isize(pdb->cfgs) >= pdb->size()) {
    // couldn't find a bad cfg that wasn't in the optimal set, so
    // step through population until a non-optimal cfg is found
    for (i = 0; i < isize(pdb->cfgs) && isize(pdb->cfgs) >= pdb->size(); i++) {
      cfgRecord *bad = pdb->getCfgRec(i);
      if (bad->inOptimalSet) continue;
      pdb->removeCfg(bad);
    }
  }

  pdb->addCfg(std::move(rec));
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
        if (composeFilename(outputBuf, "init.cfg.hjson")) {
          pdb->writePopulation(outputBuf);
        } else {
          logWarning("pmObject::addToPopulation");
          logPrintf("  writing init.l to current directory\n");
          pdb->writePopulation("init.cfg.hjson");
        }
      }
      writeScatterPlots(this);
      lastImprovement = currentIndividual;
    }
  }

  if (pass == 1) {
    if (evalQueueEmpty()) generateOffspring();

    sendToFreeEvaluators();
  }
}

void pmObject::checkQueues(void) { sendToFreeEvaluators(); }

int pmObject::addResult(const evaluationResult &result) {
  std::unique_ptr<cfgRecord> rec = removeFromPendingQueue(result.id);
  if (!rec) {
    logPrintf("Couldn't find cfg in pendingQ: %d\n", result.id);
    return 0;
  }

  rec->evalName.clear();

  for (int i = 0; i < rec->nm; i++) {
    rec->fitness[i].raw = result.raw[i];
    rec->fitness[i].std = result.std[i];
    rec->fitness[i].adj = result.adj[i] > 1e-100 ? result.adj[i] : 1e-100;
  }

  if (rec->cfg->id < pdb->advancementID) {
    // need to re-evaluate this cfg and clear any subgraph-preserving
    // flags
    rec->cfg->id = getNextCfgId();
    resetAttachmentFlags(rec->cfg.get(), SUBP);
    addToEvalQueue(std::move(rec));
  } else {
    addToPopulation(std::move(rec));
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// configuration *applyMutations(configuration *cfg) - applies mutations
//   operators to cfg
//
//////////////////////////////////////////////////////////////////////
std::unique_ptr<configuration> applyMutations(
    configuration *cfg, std::vector<std::unique_ptr<geneticOp>> *ops,
    int uniformProb) {
  std::vector<std::unique_ptr<configuration>> offspring;

  if (uniformProb) {
    for (int i = 0; i < isize(*ops); i++) {
      const int j = randomInteger() % isize(*ops);
      (*ops)[j]->apply({cfg}, &offspring);
      if (!offspring.empty()) return std::move(offspring[0]);
    }
    return NULL;
  }

  // the most recent configuration, if there was a mutation
  std::unique_ptr<configuration> mutated;
  for (const auto &op : *ops) {
    if (randomDouble() > op->prob) continue;
    op->apply({mutated ? mutated.get() : cfg}, &offspring);
    if (offspring.empty()) continue;
    mutated = std::move(offspring[0]);
    offspring.clear();
    mutationsApplied++;
  }
  return mutated;
}

void randomizeParameters(std::vector<std::unique_ptr<param>> *params,
                         int uniform = 0) {
  int i;

  for (i = 0; i < isize(*params); i++) {
    param *p = (*params)[i].get();

    if (p->constFlag == VAR) {
      if (uniform) {
        p->randomize();
      } else {
        int modification = (randomInteger() & 3) - 2;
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
//  int generatePopulation(std::vector<std::unique_ptr<configuration>> *embryos,
//  int size, std::vector<configuration *> *newCfgs,
//			   std::vector<std::unique_ptr<pmComponent>> *filters)
//
//////////////////////////////////////////////////////////////////////
int generatePopulation(std::vector<std::unique_ptr<configuration>> *embryos,
                       int size,
                       std::vector<std::unique_ptr<configuration>> *newCfgs,
                       std::vector<std::unique_ptr<pmComponent>> *filters,
                       int timeout) {
  int numPasses;
  int cnt = 0, num;
  int i, j, whichPass, idx = 0;
  std::vector<configuration *> parents;
  std::vector<std::unique_ptr<configuration>> offspring;
  std::vector<std::unique_ptr<configuration>> initialCfgs;
  std::vector<std::unique_ptr<configuration>> *cfgs = &initialCfgs;
  // copies don't keep the id
  const auto copyWithId = [](const configuration &cfg) {
    auto copy = std::make_unique<configuration>(cfg);
    copy->id = cfg.id;
    return copy;
  };

  crossoverOp xover(0.5);
  std::vector<std::unique_ptr<geneticOp>> ops;
  ops.emplace_back(new paramMutationOp(0.5));
  ops.emplace_back(new attachmentMutationOp(0.5));
  ops.emplace_back(new permutationOp(0.5));

  if (theModuleDB.numLinks() > 0 || theModuleDB.numJoints() > 0 ||
      theModuleDB.numTools() > 0 || theModuleDB.numBases() > 0) {
    ops.emplace_back(new insertionOp(0.5));
    ops.emplace_back(new moduleReplacementOp(0.5));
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
    initialCfgs.push_back(std::make_unique<configuration>(*(*embryos)[i]));
    if (applyFilters(initialCfgs.back().get(), filters)) {
      newCfgs->push_back(copyWithId(*initialCfgs.back()));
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
      if (randomInteger() & 1) {
        //  half the time, use crossover to create new configuration
        parents.push_back((*cfgs)[randomInteger() % isize(*cfgs)].get());
        parents.push_back((*cfgs)[randomInteger() % isize(*cfgs)].get());
        xover.apply(parents, &offspring);
      } else {
        offspring.push_back(std::make_unique<configuration>(
            *(*cfgs)[randomInteger() % isize(*cfgs)]));
      }

      // apply mutation to offspring and try to add to newCfgs
      for (i = 0; i < isize(offspring); i++) {
        std::unique_ptr<configuration> child = std::move(offspring[i]);
        if (auto mutated = applyMutations(child.get(), &ops)) {
          child = std::move(mutated);
        }

        for (j = 0; j < child->numPrototypes(); j++) {
          randomizeParameters(&child->getPrototype(j)->params, 1);
        }

        if (child->taskParams) {
          randomizeParameters(child->taskParams.get(), 1);
        }

        if (whichPass == 1) {
          // perform filtering
          if (isize(*cfgs) < size && applyFilters(child.get(), filters)) {
            child->id = getNextCfgId();
            cfgs->push_back(std::move(child));
          }
        } else {
          const bool passed = applyFilters(child.get(), filters);
          child->id = getNextCfgId();
          if (passed) {
            newCfgs->push_back(copyWithId(*child));
            logPrintf("+");
          }

          if (isize(*cfgs) < size) {
            // just add the cfg
            cfgs->push_back(std::move(child));
          } else {
            // get rid of the oldest cfg that doesn't pass filtering--treat
            // cfgs->list as a circular queue.
            while (applyFilters((*cfgs)[idx].get(), filters)) {
              // look for a cfg that doesn't pass filtering
              idx = (idx + 1) % isize(*cfgs);
              if (idx >= isize(*cfgs)) idx -= isize(*cfgs);
            }
            (*cfgs)[idx] = std::move(child);
            idx = (idx + 1) % isize(*cfgs);
          }
        }
      }
    }

    // either the population is full, or we've hit the timeout
    logPrintf("\nbefore filtering: %d\n", isize(*cfgs));
    logPrintf("already passed filtering: %d\n", isize(*newCfgs));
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
  int parentID1;
  int parentID2;
  std::vector<configuration *> parents;
  std::vector<std::unique_ptr<configuration>> offspring;
  std::vector<std::unique_ptr<geneticOp>> ops;
  int i;

  ops.emplace_back(new paramMutationOp(0.5));
  ops.emplace_back(new attachmentMutationOp(0.5));
  ops.emplace_back(new insertionOp(0.5));
  ops.emplace_back(new moduleReplacementOp(0.5));
  ops.emplace_back(new deletionOp(0.5));
  ops.emplace_back(new permutationOp(0.5));

  if (pdb->size() > params.popSize &&
      isize(pdb->optimalCfgs) < params.popSize) {
    // population was enlarged; we can shrink it back to the desired
    // size.

    pdb->decimate(params.popSize);
  }

  for (i = 0; i < isize(pdb->cfgs); i++) {
    resetAttachmentFlags(pdb->getCfg(i), SUBP);
  }

  // first, we need to re-evaluate the feasible cfgs in the population, since
  // there are new metrics that weren't measured before.  infeasible cfgs
  // will get deleted from the population by
  // populationDB::nextRequirementGroup
  for (i = 0; i < isize(pdb->cfgs); i++) {
    const cfgRecord *rec = pdb->getCfgRec(i);
    if (rec->feasible == 0) continue;
    const auto evaluateCopy = [&](std::unique_ptr<configuration> cfg) {
      cfg->id = getNextCfgId();
      auto copy =
          std::make_unique<cfgRecord>(std::move(cfg), params.numMetrics);
      copy->parentID1 = rec->cfg->id;
      addToEvalQueue(std::move(copy));
    };
    evaluateCopy(std::make_unique<configuration>(*rec->cfg));

    if (rec->cfg->taskParams) {
      // make another copy, with varied task params
      auto varied = std::make_unique<configuration>(*rec->cfg);
      randomizeParameters(varied->taskParams.get());
      evaluateCopy(std::move(varied));
    }
  }

  if (params.fillAtStartOfGroup) {
    for (; i < pdb->size(); i++) {
      parents.clear();
      offspring.clear();

      parent1 = pdb->chooseGoodCfg();
      configuration *cfg1 = parent1->cfg.get();
      configuration *cfg2;
      parentID1 = cfg1->id;

      if (params.reuseEmbryos && (randomInteger() & 1 == 1)) {
        int whichEmbryo = randomInteger() % isize(embryos);
        cfg2 = embryos[whichEmbryo].get();
      } else {
        parent2 = pdb->chooseRandomCfg();
        cfg2 = parent2->cfg.get();
      }
      parentID2 = cfg2->id;

      parents.push_back(cfg1);
      parents.push_back(cfg2);

      cpXover->fixSubgraphs = 0;
      cpXover->apply(parents, &offspring);

      // apply mutation to offspring and try to add to newCfgs
      for (int j = 0; j < isize(offspring); j++) {
        std::unique_ptr<configuration> child = std::move(offspring[j]);
        if (auto mutated = applyMutations(child.get(), &ops)) {
          child = std::move(mutated);
        }

        for (int k = 0; k < child->numPrototypes(); k++) {
          randomizeParameters(&child->getPrototype(k)->params);
        }

        if (child->taskParams) {
          randomizeParameters(child->taskParams.get());
        }

        if (!applyFilters(child.get(), filters.get())) continue;

        auto rec =
            std::make_unique<cfgRecord>(std::move(child), params.numMetrics);
        rec->parentID1 = parentID1;
        rec->parentID2 = parentID2;

        if (pdb->weightByInstance) {
          if (pdb->inHash(rec.get())) {
            if (cfgRecord *added = pdb->addCfg(std::move(rec))) {
              added->cfg->id = getNextCfgId();
            }
          } else {
            rec->cfg->id = getNextCfgId();
            addToEvalQueue(std::move(rec));
          }
        } else {
          // we should try to generate a new cfg that's not already in the
          // population
          int cnt;

          for (cnt = 0; cnt < 10 && pdb->inHash(rec.get()); cnt++) {
            auto mutated = applyMutations(rec->cfg.get(), &ops, 1);
            if (mutated && applyFilters(mutated.get(), filters.get())) {
              rec->cfg = std::move(mutated);
            }
          }

          if (cnt < 10) {
            rec->cfg->id = getNextCfgId();
            addToEvalQueue(std::move(rec));
          }
        }
      }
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
