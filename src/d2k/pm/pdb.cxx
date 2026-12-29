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
//   $Id: pdb.cxx,v 1.11 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pdb.cxx,v $
//   Revision 1.11  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <configuration.h>
#include <genOps.h>
#include <synDB.h>
#include <parseCfg.h>
#include <pdb.h>
#include <df.h>
#include <req.h>
#include <messages.h>

#define MODULE_HASH_SIZE 512
#define PARAMETER_HASH_SIZE 64  // note: minimum size

extern int debugID;
extern int getNextCfgId(void);

populationDB::populationDB(int Size, int NumMetrics) {
  maxSize = Size;
  nmetrics = NumMetrics;

  cfgs = new ptrList(maxSize);
  optimalCfgs = new ptrList;
  cfgHash = new ptrHash(maxSize * 2);
  sumAdj = new double[nmetrics];
  sumInv = new double[nmetrics];
  optSumInv = new double[nmetrics];
  metricWt = new double[nmetrics];
  metricSense = new int[nmetrics];

  bzero(sumAdj, nmetrics * sizeof(double));
  bzero(sumInv, nmetrics * sizeof(double));
  bzero(optSumInv, nmetrics * sizeof(double));

  weightByInstance = 0;
  strictlyOptimal = 0;

  totalCfgs = 0;
  numFeasible = 0;
  selector = NULL;
  advancementID = -1;
  preventDuplicates = 1;
}

populationDB::~populationDB(void) {
  deleteCfgs();
  delete cfgs;
  delete optimalCfgs;
  delete cfgHash;
  delete[] sumAdj;
  delete[] sumInv;
  delete[] optSumInv;
  delete[] metricWt;
  delete[] metricSense;
  if (selector) delete selector;
}

void populationDB::deleteCfgs(void) {
  cfgRecord *temp;
  int i;

  for (i = 0; i < cfgs->n; i++) {
    temp = getCfgRec(i);
    delete temp;
  }
  cfgs->n = 0;

  // clear out hash table, too

  for (i = 0; i < cfgHash->nbins; i++) {
    ptrHash *paramHash = cfgHash->getHash(i);

    if (paramHash) delete paramHash;
    /*
    if (!paramHash) continue;

    for (int j = 0; j < paramHash->nbins; j++) {
      ptrList *paramList = paramHash->bins[j];
      if (paramList) delete paramList;
    }
    delete paramHash;
    */
  }
}

cfgRecord *populationDB::getCfgRecByID(int id) {
  for (int i = 0; i < cfgs->n; i++) {
    if (getCfg(i)->id == id) {
      return getCfgRec(i);
    }
  }
  return NULL;
}

//////////////////////////////////////////////////////////////////////
//
//  int populationDB::addCfg(cfgRecord *cr)
//
//     checks to see if cr is already in the population.  if so,
//     the # instances is increased by cr->instances.  if not, cr is added.
//     stats are updated.
//
//  returns: -1 on error
//            1 if cfg was already in hash table
//            0 if cfg wasn't in hash table
//
//////////////////////////////////////////////////////////////////////
int populationDB::addCfg(cfgRecord *cr) {
  cfgRecord *tableRec = NULL;
  int i;

  if (preventDuplicates) tableRec = addToHash(cr);

  if (!tableRec && cfgs->n >= maxSize) {
    logWarning("populationDB::addCfg");
    logPrintf("  No room left in population.\n");
    increaseSize((int)(cfgs->n * 1.1 + 0.5));
  }

  if (cr->cfg->id < advancementID) {
    // cfg may have SUBP flags left from last requirement group
    resetAttachmentFlags(cr->cfg, SUBP);
  }
#if 0
  if (checkAttachmentFlags(cr->cfg)) {
    logPrintf("found cfg w/ subp flags: id = %d\n", cr->cfg->id);
    logPrintf("  parents = %d %d\n", cr->parentID1, cr->parentID2);
  }
#endif

  if (tableRec) {
    if (weightByInstance)
      tableRec->instances += cr->instances;
    else
      return 1;
  } else
    tableRec = cr;

  if (weightByInstance)
    totalCfgs += cr->instances;
  else
    totalCfgs++;

  if (updateOptimalSet(tableRec)) {
    int setLimit = cfgs->n;
    if (maxSize < cfgs->n) setLimit = maxSize;

    if (optimalCfgs->n > setLimit * 0.3 && !strictlyOptimal) {
      if (selector && (selector->currentIndex == selector->groups->n - 1 ||
                       !selector->currentGroup->satisfied)) {
        logPrintf("Switching to strictly-optimal for optimal set.\n");
        strictlyOptimal = 1;
        ptrList oldOpt(*optimalCfgs);

        clearOptimalSet();
        for (int i = 0; i < oldOpt.n; i++) {
          updateOptimalSet((cfgRecord *)(oldOpt.list[i]));
        }
      }
    } else if (strictlyOptimal && optimalCfgs->n < setLimit * 0.1) {
      strictlyOptimal = 0;
      logPrintf("Switching to non-inferior for optimal set.\n");
    }
  }

  if (cr->feasible) numFeasible++;

  // update fitness sums
  // NOTE: sumInv[i] is NOT weighted by the # of instances
  for (i = 0; i < nmetrics; i++) {
    if (weightByInstance) {
      sumAdj[i] += tableRec->fitness[i].adj * cr->instances;
    } else {
      sumAdj[i] += tableRec->fitness[i].adj;
    }

    if (isNan(sumAdj[i])) {
      logWarning("populationDB::addCfg");
      logPrintf("  found Nan: sumAdj[%d]\n", i);
      logPrintf("  adding cfg %d.  fitness[i]->adj = %g, instances = %d\n",
                cr->cfg->id, cr->fitness[i].adj, cr->instances);
    }

    sumInv[i] += 1.0 / tableRec->fitness[i].adj;
  }

  if (selectionMode == mdf || selectionMode == req) {
    for (i = 0; i < mdfExpr::mdfEList->n; i++) {
      mdfExpr *e = (mdfExpr *)(mdfExpr::mdfEList->list[i]);

      if (weightByInstance) {
        // mdfExpr::updateForAdd() assumes 1 instance, so call it
        // for each instance
        for (int j = 0; j < cr->instances; j++) {
          e->updateForAdd(tableRec);
        }
      } else {
        e->updateForAdd(tableRec);
      }
    }
  }

  // add cfg to list, and set index
  cfgs->addPtr(cr);
  cr->index = cfgs->n - 1;

  return 0;
}

//////////////////////////////////////////////////////////////////////
//
//  int populationDB::removeCfg(cfgRecord *cr)
//     removes cr from the population.
//
//     NOTE: this actually removes ALL instances of cr; it doesn't
//           just decrement cr->instances and remove cr if there
//           aren't any instances left.  This is done because
//           removeCfg is called when room for a new cfg is required.
//           addCfg is different: it adds cr to the population if
//           it's not already in there; if it's already present, it
//           just increments the # of instances.
//
////////////////////////////////////////////////////////////////////
int populationDB::removeCfg(cfgRecord *cr) {
  int i;

  if (cfgs->n <= 0) {
    logPrintf("no configurations in population.\n");
    return 0;
  } else if (cr->index < 0 || cr->index >= cfgs->n) {
    logPrintf("bad index: %d\n", cr->index);
    return 0;
  } else if (cfgs->list[cr->index] != cr) {
    logPrintf("cfgRec has wrong index: %d\n", cr->index);
    return 0;
  }

  if (cr->feasible) numFeasible--;

  // update fitness sums
  // NOTE:  sumInv[i] is NOT weighted by # instances
  for (i = 0; i < nmetrics; i++) {
    if (weightByInstance) {
      sumAdj[i] -= cr->fitness[i].adj * cr->instances;
    } else {
      sumAdj[i] -= cr->fitness[i].adj;
    }

    if (isNan(sumAdj[i])) {
      logPrintf("found Nan: sumAdj[%d]\n", i);
      logPrintf("  removing cfg %d.  fitness[i]->adj = %g, instances = %d\n",
                cr->cfg->id, cr->fitness[i].adj, cr->instances);
    }

    sumInv[i] -= 1.0 / cr->fitness[i].adj;
  }

  removeFromHash(cr);

  if (weightByInstance)
    totalCfgs -= cr->instances;
  else
    totalCfgs--;

  // move last cfg into cr's spot and set its index correctly
  cfgRecord *temp = getCfgRec(cfgs->n - 1);
  temp->index = cr->index;
  cfgs->list[cr->index] = temp;
  cfgs->n--;
  cr->index = -1;

  if (selectionMode == mdf || selectionMode == req) {
    for (i = 0; i < mdfExpr::mdfEList->n; i++) {
      mdfExpr *e = (mdfExpr *)(mdfExpr::mdfEList->list[i]);

      if (weightByInstance) {
        // mdfExpr::updateForRemove() assumes 1 instance, so call it
        // for each instance
        for (int j = 0; j < cr->instances; j++) {
          e->updateForRemove(cr);
        }
      } else {
        e->updateForRemove(cr);
      }
    }
  }

  return 1;
}

cfgRecord *populationDB::chooseRandomCfg(void) {
  int i;

  i = lrand48() % cfgs->n;
  return getCfgRec(i);
}

cfgRecord *populationDB::chooseGoodCfg(void) {
  double d;
  double sum;
  int i, whichMetric;
  cfgRecord *rec;

  if (selectionMode == weightedSum) {
    d = 0;
    for (i = 0; i < nmetrics; i++) {
      d += sumAdj[i] * metricWt[i];
    }
    d = drand48() * d;

    sum = 0;
    if (weightByInstance) {
      for (i = 0; i < cfgs->n; i++) {
        rec = getCfgRec(i);
        for (int j = 0; j < nmetrics; j++) {
          sum += rec->fitness[j].adj * metricWt[j] * rec->instances;
        }
        if (d < sum) return rec;
      }
    } else {
      for (i = 0; i < cfgs->n; i++) {
        rec = getCfgRec(i);
        for (int j = 0; j < nmetrics; j++) {
          sum += rec->fitness[j].adj * metricWt[j];
        }
        if (d < sum) return rec;
      }
    }
  } else if (selectionMode == mdf || selectionMode == req) {
    if (selectionMode == mdf) {
      whichMetric = dfStatement::theMDF->eval();
    } else {
      if (drand48() < 0.1)
        whichMetric = lrand48() % nmetrics;
      else
        whichMetric = selector->chooseMetric();
    }

    d = drand48() * sumAdj[whichMetric];

    sum = 0;
    if (weightByInstance) {
      for (i = 0; i < cfgs->n; i++) {
        rec = getCfgRec(i);
        sum += rec->fitness[whichMetric].adj * rec->instances;
        if (d < sum) return getCfgRec(i);
      }
    } else {
      for (i = 0; i < cfgs->n; i++) {
        rec = getCfgRec(i);
        sum += rec->fitness[whichMetric].adj;
        if (d < sum) return getCfgRec(i);
      }
    }
  } else if (selectionMode == cdf) {
    cfgRecord *cfg1 = getCfgRec(lrand48() % cfgs->n);
    cfgRecord *cfg2 = getCfgRec(lrand48() % cfgs->n);
    dfStatement::setContext(this, nmetrics, cfg1, cfg2);
    if (dfStatement::theCDF->eval() == 1) return cfg1;
    return cfg2;
  } else {
    logPrintf("pdb->selectionMode not set!\n");
    fflush(stdout);
    abort();
  }
  return getCfgRec(cfgs->n - 1);
}

cfgRecord *populationDB::chooseBadCfg(void) {
  double d;
  double sum;
  int i, whichMetric;

  if (selectionMode == weightedSum) {
    d = 0;
    for (i = 0; i < nmetrics; i++) {
      d += (sumInv[i] - optSumInv[i]) * metricWt[i];
    }
    d = drand48() * d;

    sum = 0;
    for (i = 0; i < cfgs->n; i++) {
      cfgRecord *rec = getCfgRec(i);

      if (!rec->inOptimalSet) {
        for (int j = 0; j < nmetrics; j++) {
          sum += metricWt[i] / rec->fitness[j].adj;
        }
        if (d < sum) return rec;
      }
    }
  } else if (selectionMode == mdf || selectionMode == req) {
    if (selectionMode == mdf) {
      whichMetric = dfStatement::theMDF->eval();
    } else {
      whichMetric = selector->chooseMetric();
    }

    d = drand48() * (sumInv[whichMetric] - optSumInv[whichMetric]);

    // if (sumInv[whichMetric] < 1e-20) return chooseRandomCfg();

    sum = 0;
    for (i = 0; i < cfgs->n; i++) {
      cfgRecord *rec = getCfgRec(i);
      if (!rec->inOptimalSet) {
        sum += 1.0 / rec->fitness[whichMetric].adj;
        if (d < sum) return rec;
      }
    }
  } else if (selectionMode == cdf) {
    cfgRecord *cfg1 = getCfgRec(lrand48() % cfgs->n);
    cfgRecord *cfg2 = getCfgRec(lrand48() % cfgs->n);
    dfStatement::setContext(this, nmetrics, cfg1, cfg2);
    if (dfStatement::theCDF->eval() == 1) return cfg2;
    return cfg1;
  } else {
    logPrintf("pdb->selectionMode not set!\n");
    fflush(stdout);
    abort();
  }

  return getCfgRec(cfgs->n - 1);
}

int populationDB::nextRequirementGroup(int clearSubgraphFlags) {
  int i;

  if (selectionMode != req) {
    logWarning("populationDB::nextRequirementGroup");
    logPrintf("  bad selection mode %d\n", selectionMode);
    return 0;
  }
  if (selector->currentIndex >= selector->groups->n - 1) return 0;
  clearOptimalSet();
  numFeasible = 0;

  if (!selector->satisfied()) {
    logWarning("populationDB::nextRequirementGroup");
    logPrintf("  Warning: selector not satisfied before culling\n");
    logPrintf("  (currentGroup = %d)\n", selector->currentIndex);
    return 0;
  }
  logPrintf("Moving to next requirement group.  Current = %d\n",
            selector->currentIndex);

  selector->currentGroup->reset();
  logPrintf("feasible cfgs: ");
#if USE_NEW_REQ_ADV
  for (i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = getCfgRec(i);

    if (rec->feasible) {
      logPrintf("%d ", rec->cfg->id);
    }
    if (clearSubgraphFlags) {
      resetAttachmentFlags(rec->cfg, SUBP);
    }
    rec->feasible = 0;
  }
  logPrintf("\n");
#else
  for (i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = getCfgRec(i);
    if (!selector->acceptable(rec)) {
      removeCfg(rec);
      i--;
    } else {
      rec->feasible = 0;  // clear it for the next stage
      if (clearSubgraphFlags) {
        resetAttachmentFlags(rec->cfg, SUBP);
        logPrintf("%d ", rec->cfg->id);
      }
    }
  }
#endif
  int retval = selector->moveToNext();

#if 0
  // this is commented out 'cause metrics from prev req. group may *decrease*
  // when cfgs are re-evaluated; we need to start off the optimal set
  // w/ cfgs that have been re-eval for new metrics
  numFeasible = 0;
  strictlyOptimal = 0;
  for (i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = getCfgRec(i);
    updateOptimalSet(rec);
    if (rec->feasible) numFeasible++;
  }
  logPrintf("cfgs after culling: %d\n", cfgs->n);
  logPrintf("      optimal cfgs: %d\n", optimalCfgs->n);
  logPrintf("      feasible cfgs: %d\n", numFeasible);
#endif

  return retval;
}

static populationDB *sortObj;

int cfgCompSum(const void *ptr1, const void *ptr2) {
  const cfgRecord *cfg1 = *(cfgRecord **)ptr1;
  const cfgRecord *cfg2 = *(cfgRecord **)ptr2;
  double sum1 = 0, sum2 = 0;

  for (int i = 0; i < cfg1->nm; i++) {
    sum1 += cfg1->fitness[i].adj * sortObj->metricWt[i];
    sum2 += cfg2->fitness[i].adj * sortObj->metricWt[i];
  }
  if (sum1 > sum2)
    return -1;
  else if (sum1 < sum2)
    return 1;
  return 0;
}

int cfgCompCDF(const void *ptr1, const void *ptr2) {
  const cfgRecord *cfg1 = *(cfgRecord **)ptr1;
  const cfgRecord *cfg2 = *(cfgRecord **)ptr2;

  dfStatement::setContext(sortObj, sortObj->numMetrics(), cfg1, cfg2);

  if (dfStatement::theCDF->eval() == 1) return -1;
  return 1;
}

void populationDB::clearOptimalSet(void) {
  for (int i = 0; i < optimalCfgs->n; i++) {
    cfgRecord *c = (cfgRecord *)(optimalCfgs->list[i]);
    c->inOptimalSet = 0;
  }

  optimalCfgs->clear();
}

int populationDB::updateOptimalSet(cfgRecord *cr) {
  int newBetter, oldBetter;
  int i, j, maxMetric = numMetrics(), minMetric = 0;
  int wasEqual = 0;

  lastAddedCfgWasBetter = 0;
  if (selector) {
    maxMetric = selector->currentGroup->maxMetric + 1;
    cr->feasible = selector->acceptable(cr);

    if (selector->currentIndex > 0) {
      requirementGroup *prevGroup =
          selector->getGroup(selector->currentIndex - 1);
      if (!prevGroup->satisfied) {
        prevGroup->acceptable(cr);
        if (prevGroup->satisfied) {
          // this cfg was the first to satisfy previous requirement
          // group; now cull based on satisfying that group
          clearOptimalSet();
        }
      }
      if (prevGroup->satisfied) {
        minMetric = prevGroup->maxMetric + 1;
        if (!cr->feasible && !prevGroup->acceptable(cr)) {
          // previous group was satisfied, but cfg wasn't acceptable
          // by it
          return 0;
        }
      } else
        minMetric = 0;  // previous group no longer satisfied
    }
  } else if (dfStatement::theFDF) {
    dfStatement::setContext(this, this->numMetrics(), cr, NULL);
    cr->feasible = dfStatement::theFDF->eval();
  } else {
    cr->feasible = 1;
  }

  for (i = 0; i < optimalCfgs->n; i++) {
    cfgRecord *c = (cfgRecord *)(optimalCfgs->list[i]);
    newBetter = oldBetter = 0;

    if (!cr->feasible && c->feasible) return 0;

    if (cr->feasible == c->feasible) {
      for (int j = minMetric; j < maxMetric; j++) {
#if 1
        if (cr->fitness[j].adj > c->fitness[j].adj)
          newBetter++;
        else if (cr->fitness[j].adj < c->fitness[j].adj)
          oldBetter++;
#else
        if (metricSense[j] == 1) {
          // bigger is better
          if (cr->fitness[j].raw > c->fitness[j].raw)
            newBetter++;
          else if (cr->fitness[j].raw < c->fitness[j].raw)
            oldBetter++;
        } else {
          if (cr->fitness[j].raw < c->fitness[j].raw)
            newBetter++;
          else if (cr->fitness[j].raw > c->fitness[j].raw)
            oldBetter++;
        }
#endif
      }

      if (newBetter == 0) {
        if (oldBetter > 0 || strictlyOptimal) {
          return 0;
        } else
          wasEqual = 1;
      }
    }

    if (newBetter > 0 && oldBetter == 0 || cr->feasible && !c->feasible) {
      // new cfg was equal to or better in all metrics, so remove the old
      // one
      c->inOptimalSet = 0;
      optimalCfgs->list[i] = optimalCfgs->list[--optimalCfgs->n];
      for (j = 0; j < numMetrics(); j++) {
        optSumInv[j] -= 1.0 / c->fitness[j].adj;
      }
      i--;
      lastAddedCfgWasBetter = 1;
    }
  }

  if (lastAddedCfgWasBetter == 0 && wasEqual == 1 &&
      optimalCfgs->n > 0.3 * cfgs->n) {
    // was only equal to another optimal cfg; don't bother adding it
    // since the optimal set is big already
    return 0;
  }

  if (cr->feasible) lastAddedCfgWasBetter = 1;

  // wasn't inferior to any cfg in the set, so add it
  optimalCfgs->addPtr(cr);
  cr->inOptimalSet = 1;

  for (j = 0; j < numMetrics(); j++) {
    optSumInv[j] += 1.0 / cr->fitness[j].adj;
  }

  return 1;
}

void populationDB::decimate(int newSize) {
  int i = 0;
  int limit = cfgs->n * 3;

  // first, get rid of worst cfgs while not touching feasible or optimal
  // cfgs
  for (i = 0; i < limit && cfgs->n > newSize; i++) {
    cfgRecord *rec = chooseBadCfg();
    if (rec->inOptimalSet || rec->feasible) {
      continue;
    }
    removeCfg(rec);
    delete rec;
  }

  // now choose cfgs randomly, still not touching feasible or optimal
  if (cfgs->n > newSize) {
    logPrintf("timed out in populationDB::decimate; nuking random cfgs now\n");
    for (i = 0; i < limit && cfgs->n > newSize; i++) {
      cfgRecord *rec = chooseRandomCfg();
      if (rec->inOptimalSet || rec->feasible) {
        continue;
      }
      removeCfg(rec);
      delete rec;
    }
  }

  // choose cfgs randomly, deleting feasible (but non-optimal) cfgs
  if (cfgs->n > newSize) {
    for (i = 0; i < limit && cfgs->n > newSize; i++) {
      cfgRecord *rec = chooseRandomCfg();
      if (rec->inOptimalSet) {
        continue;
      }
      removeCfg(rec);
      delete rec;
    }
  }

  maxSize = newSize;
  clearOptimalSet();

  strictlyOptimal = 1;

  for (i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = getCfgRec(i);
    updateOptimalSet(rec);
    if (!rec->inOptimalSet && cfgs->n > maxSize) {
      removeCfg(rec);
      delete rec;
      i--;
    }
  }
  strictlyOptimal = 0;

  logPrintf("decimated: new size = %d\n", cfgs->n);
}

void populationDB::increaseSize(int newSize) {
  if (newSize < maxSize) {
    logPrintf("populationDB::increaseSize() called with smaller size: %d\n",
              newSize);
    return;
  }

  maxSize = newSize;

  logPrintf("increased population size to %d\n", maxSize);
}

void populationDB::writeOptimalSet(const char *filename) {
  sortObj = this;

  FILE *fp = fopen(filename, "w");

  if (!fp) {
    logPrintf("Couldn't open file %s for output.\n");
    return;
  }
#if 0
  if (selectionMode == cdf) {
    qsort(optimalCfgs->list, optimalCfgs->n, sizeof(void *), cfgCompCDF);
  } else {
    qsort(optimalCfgs->list, optimalCfgs->n, sizeof(void *), cfgCompSum);
  }
#endif
  for (int i = 0; i < optimalCfgs->n; i++) {
    cfgRecord *rec = (cfgRecord *)(optimalCfgs->list[i]);

    fprintf(fp, "%d\n", rec->cfg->id);
    fprintf(fp, "%d %lu %lu\n", rec->instances, rec->moduleKey, rec->paramKey);

    for (int j = 0; j < nmetrics; j++) {
      int instances = weightByInstance ? rec->instances : 1;
      fprintf(fp, "%g %g %g %g %g\n", rec->fitness[j].raw, rec->fitness[j].std,
              rec->fitness[j].adj, instances * rec->fitness[j].adj / sumAdj[j],
              1 / (rec->fitness[j].adj * sumInv[j]));
    }
    writeCfg(rec->cfg, fp);
    fprintf(fp, "\n\n");
  }
  fflush(fp);
  fclose(fp);
}

void populationDB::writeFeasibleSet(const char *filename) {
  sortObj = this;

  FILE *fp = fopen(filename, "w");

  if (!fp) {
    logPrintf("Couldn't open file %s for output.\n");
    return;
  }

  for (int i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = (cfgRecord *)(cfgs->list[i]);
    if (!rec->feasible) continue;

    fprintf(fp, "%d\n", rec->cfg->id);
    fprintf(fp, "%d %lu %lu\n", rec->instances, rec->moduleKey, rec->paramKey);

    for (int j = 0; j < nmetrics; j++) {
      int instances = weightByInstance ? rec->instances : 1;
      fprintf(fp, "%g %g %g %g %g\n", rec->fitness[j].raw, rec->fitness[j].std,
              rec->fitness[j].adj, instances * rec->fitness[j].adj / sumAdj[j],
              1 / (rec->fitness[j].adj * sumInv[j]));
    }
    writeCfg(rec->cfg, fp);
    fprintf(fp, "\n\n");
  }
  fflush(fp);
  fclose(fp);
}

void populationDB::writePopulation(const char *filename) {
  FILE *fp = fopen(filename, "w");

  if (!fp) {
    logPrintf("Couldn't open file %s for output.\n");
    return;
  }

  sortObj = this;
#if 0
  if (selectionMode == cdf) {
    qsort(cfgs->list, cfgs->n, sizeof(void *), cfgCompCDF);
  } else {
    qsort(cfgs->list, cfgs->n, sizeof(void *), cfgCompSum);
  }
#endif
  for (int i = 0; i < cfgs->n; i++) {
    cfgRecord *rec = getCfgRec(i);
    rec->index = i;

    fprintf(fp, "%d\n", rec->cfg->id);
    fprintf(fp, "%d %lu %lu\n", rec->instances, rec->moduleKey, rec->paramKey);

    for (int j = 0; j < nmetrics; j++) {
      int instances = weightByInstance ? rec->instances : 1;
      fprintf(fp, "%g %g %g %g %g\n", rec->fitness[j].raw, rec->fitness[j].std,
              rec->fitness[j].adj, instances * rec->fitness[j].adj / sumAdj[j],
              1 / (rec->fitness[j].adj * sumInv[j]));
    }
    writeCfg(rec->cfg, fp);
    fprintf(fp, "\n\n");
  }
  fflush(fp);
  fclose(fp);
}

void computeKeys(configuration *cfg, unsigned long &moduleHash,
                 unsigned long &paramHash) {
  unsigned long paramSum = 0;
  moduleHash = paramHash = 0;
  int j;

  for (int i = 0; i < cfg->prototypes->n; i++) {
    module *m = cfg->getPrototype(i);

    moduleHash *= numModuleTypes();
    moduleHash += m->classID();

    for (j = 0; j < m->numParams(); j++) {
      param *p = m->getParam(j);
      if (p->constFlag) continue;
      paramHash <<= p->bits;
      paramHash += p->ival;
      paramSum += p->ival;
    }
    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);
      if (att->constFlag) continue;
      paramHash <<= att->twist.bits;
      paramHash += att->twist.ival;
    }
  }

  if (cfg->taskParams && cfg->taskParams->n > 0) {
    for (int i = 0; i < cfg->numTaskParams(); i++) {
      param *p = cfg->getTaskParam(i);
      if (p->constFlag) continue;
      paramHash <<= p->bits;
      paramHash += p->ival;
      paramSum += p->ival;
    }
  }

  moduleHash += paramSum;
}

int numHashSearches = 0;
int numHashIterations = 0;

cfgRecord *populationDB::addToHash(cfgRecord *rec) {
  if (rec->moduleKey == 0 && rec->paramKey == 0) {
    computeKeys(rec->cfg, rec->moduleKey, rec->paramKey);
  }

  if (!(numHashSearches % 100) && numHashSearches > 0) {
    logPrintf("hash ratio: %.3f\n",
              numHashIterations / (double)numHashSearches);
  }

  numHashSearches++;

  // first, get the hash table for the module key
  ptrHash *paramHash = cfgHash->getHash(rec->moduleKey);

  if (paramHash) {
    ptrList *cfgList = paramHash->getBin(rec->paramKey);
    if (cfgList) {
      // there was an entry for the parameter key, so look
      // at all cfgs in the bin

      for (int i = 0; i < cfgList->n; i++) {
        numHashIterations++;
        cfgRecord *tableRec = (cfgRecord *)(cfgList->list[i]);
        if (*rec->cfg == *tableRec->cfg) {
          if (weightByInstance) tableRec->instances += rec->instances;
          return tableRec;
        }
      }
    }
    // fell through, so the cfgRecord wasn't found in the param hash
    // table; add it

    paramHash->addPtr(rec, rec->paramKey);
  } else {
    // no hash table for the given module key exists, so create
    // one and add it.
    ptrHash *paramHash = cfgHash->addHash(
        rec->moduleKey,
        cfgs->n > PARAMETER_HASH_SIZE ? cfgs->n : PARAMETER_HASH_SIZE);

    paramHash->addPtr(rec, rec->paramKey);
  }

  return NULL;
}

cfgRecord *populationDB::removeFromHash(cfgRecord *rec) {
  if (rec->moduleKey == 0 && rec->paramKey == 0) {
    computeKeys(rec->cfg, rec->moduleKey, rec->paramKey);
  }

  // first, get the hash table for the module key
  ptrHash *paramHash = cfgHash->getHash(rec->moduleKey);

  if (paramHash) {
    ptrList *cfgList = paramHash->getBin(rec->paramKey);

    if (cfgList) {
      // there was an entry for the parameter key, so look
      // at all cfgs in the bin
      for (int i = 0; i < cfgList->n; i++) {
        cfgRecord *tableRec = (cfgRecord *)(cfgList->list[i]);
        if (rec == tableRec) {
          cfgList->removePtr(i);
          return tableRec;
        }
      }
    }
  } else {
    logWarning("populationDB::removeFromHash");
    logPrintf("  moduleList not found for cfg %d\n", rec->cfg->id);
  }

  // fell through, so the cfgRecord wasn't found in the hash table
  logWarning("populationDB::removeFromHash");
  logPrintf("  Couldn't find cfg %d in table.\n", rec->cfg->id);
  return NULL;
}

cfgRecord *populationDB::inHash(cfgRecord *rec) {
  computeKeys(rec->cfg, rec->moduleKey, rec->paramKey);

  // first, get the hash table for the module key
  ptrHash *paramHash = cfgHash->getHash(rec->moduleKey);

  if (paramHash) {
    ptrList *cfgList = paramHash->getBin(rec->paramKey);
    if (cfgList) {
      // there was an entry for the parameter key, so look
      // at all cfgs in the bin

      for (int i = 0; i < cfgList->n; i++) {
        cfgRecord *tableRec = (cfgRecord *)(cfgList->list[i]);
        if (*rec->cfg == *tableRec->cfg) {
          return tableRec;
        }
      }
    }
  }

  return NULL;
}
