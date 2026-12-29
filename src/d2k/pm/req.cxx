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
//   $Id: req.cxx,v 1.7 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: req.cxx,v $
//   Revision 1.7  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <synObject.h>

#include <log.h>
#include <containers.h>
#include <messages.h>
#include <pdb.h>
#include <df.h>
#include "df_grammar.h"
#include <req.h>

requirement::requirement(int WhichMetric, int Priority, int RelOp,
                         double Thresh) {
  whichMetric = WhichMetric;
  priority = Priority;
  relOp = RelOp;
  thresh = Thresh;
  satisfied = 0;

  if (relOp != NOP)
    fpc = new mdfFPC(whichMetric, relOp, thresh);
  else
    fpc = NULL;
}

requirement::~requirement(void) {
  if (fpc) delete fpc;
}

double requirement::weight(void) {
  if (!satisfied || !fpc) return 2;
  if (fpc->numPositive == 0) satisfied = 0;
  return 1 - fpc->getVal();
}

int requirement::acceptable(cfgRecord *cfg) {
  int ok = 0;

  switch (relOp) {
    case LTE:
      if (cfg->fitness[whichMetric].raw <= thresh) ok = 1;
      break;
    case LT:
      if (cfg->fitness[whichMetric].raw < thresh) ok = 1;
      break;
    case GTE:
      if (cfg->fitness[whichMetric].raw >= thresh) ok = 1;
      break;
    case GT:
      if (cfg->fitness[whichMetric].raw > thresh) ok = 1;
      break;
    case EQ:
      if (cfg->fitness[whichMetric].raw == thresh) ok = 1;
      break;
    case NE:
      if (cfg->fitness[whichMetric].raw != thresh) ok = 1;
      break;
    case NOP:
      ok = 1;
      break;
  }

  if (ok) satisfied = 1;

  return ok;
}

void requirement::print(void) {
  logPrintf("  metric %d    pri = %d   satisfied = %d\n", whichMetric, priority,
            satisfied);
  switch (relOp) {
    case NOP:
      logPrintf("      no acceptance threshold.\n");
      break;
    case LTE:
      logPrintf("      <= %g\n", thresh);
      break;
    case LT:
      logPrintf("      < %g\n", thresh);
      break;
    case GTE:
      logPrintf("      >= %g\n", thresh);
      break;
    case GT:
      logPrintf("      > %g\n", thresh);
      break;
    case EQ:
      logPrintf("      == %g\n", thresh);
      break;
    case NE:
      logPrintf("      != %g\n", thresh);
      break;
  }
}

requirementGroup::requirementGroup(int Priority) {
  priority = Priority;

  requirements = new std::vector<requirement *>;
  satisfied = 0;
  maxMetric = -1;
}

requirementGroup::~requirementGroup(void) {
  // NOTE: does not delete individual requirements, since they
  // may be shared between groups
  delete requirements;
}

int requirementGroup::acceptable(cfgRecord *cfg) {
  int retval = 1;

  for (int i = 0; i < isize(*requirements); i++) {
    if (!getReq(i)->acceptable(cfg)) retval = 0;
  }

  if (retval == 1) {
    /*
    logPrintf("found acceptable cfg:\n");
    for (i = 0; i < requirements->n; i++) {
      int which = getReq(i)->whichMetric;
      getReq(i)->print();
      logPrintf("  cfg->fitness[%d] = %g\n", which, cfg->fitness[which]);
    }
    */
    satisfied = 1;
  }
  return retval;
}

int requirementGroup::chooseMetric(void) {
  double sum = 0;
  int i;

  for (i = 0; i < isize(*requirements); i++) {
    sum += getReq(i)->weight();
  }

  sum *= drand48();
  for (i = 0; i < isize(*requirements); i++) {
    sum -= getReq(i)->weight();
    if (sum < 0) return getReq(i)->whichMetric;
  }

  return getReq(isize(*requirements) - 1)->whichMetric;
}

void requirementGroup::reset(void) {
  for (int i = 0; i < isize(*requirements); i++) {
    getReq(i)->reset();
  }
  satisfied = 0;
}

void requirementGroup::print(void) {
  logPrintf("Requirement: priority = %d\n", priority);
  logPrintf("             satisfied = %d\n", satisfied);
  for (int i = 0; i < isize(*requirements); i++) {
    getReq(i)->print();
  }
  logPrintf("\n");
  satisfied = 0;
}

metricSelector::metricSelector(metricSpecifierList *spec) {
  int i, j;
  requirementGroup *group, *prevGroup;
  // int leastPriority = spec->specs[spec->numMetrics-1].priority;

  currentIndex = 0;
  groups = new std::vector<requirementGroup *>;
  requirements = new std::vector<requirement *>;

  prevGroup = group = NULL;

  for (i = 0; i < spec->numMetrics; i++) {
    metricSpecifier *ms = &spec->specs[i];
    requirement *req =
        new requirement(i, ms->priority, ms->op, ms->acceptanceThresh);
    /*
    if (ms->op == NOP && ms->priority < leastPriority) {
      logPrintf("Only least-priority metrics may not specify an acceptance"
                "threshold.\n");
      exit(-1);
    }
    */
    if (!group || group->priority < ms->priority) {
      prevGroup = group;
      group = new requirementGroup(ms->priority);
      groups->push_back(group);

      // add requirements from prev. group
      if (prevGroup) {
        for (j = 0; j < isize(*prevGroup->requirements); j++) {
          group->requirements->push_back(prevGroup->getReq(j));
        }
      }
    }

    group->requirements->push_back(req);
    if (req->whichMetric > group->maxMetric) {
      group->maxMetric = req->whichMetric;
    }
    requirements->push_back(req);
  }

  currentGroup = getGroup(0);

  print();
}

metricSelector::~metricSelector(void) {
  int i;

  for (i = 0; i < isize(*groups); i++) {
    delete getGroup(i);
  }
  for (i = 0; i < isize(*requirements); i++) {
    delete getReq(i);
  }
}

void metricSelector::reset(void) {
  currentGroup = 0;

  for (int i = 0; i < isize(*groups); i++) {
    getGroup(i)->reset();
  }
}

int metricSelector::acceptable(cfgRecord *cfg) {
  if (currentGroup->acceptable(cfg)) {
    return 1;
  }

  return 0;
}

int metricSelector::moveToNext(void) {
  if (currentIndex < isize(*groups) - 1) {
    currentGroup = getGroup(++currentIndex);
    for (int i = 0; i < isize(*groups); i++) {
      getGroup(i)->reset();
    }
    return 1;
  }

  return 0;
}

void metricSelector::readActiveMetrics(char active[MAX_METRICS]) {
  int i;

  bzero(active, MAX_METRICS * sizeof(char));

  logPrintf("active metrics:\n");
  for (i = 0; i < isize(*currentGroup->requirements); i++) {
    int which = getReq(i)->whichMetric;
    active[which] = 1;
    logPrintf("%d ", which);
  }
  logPrintf("\n");
}

void metricSelector::print(void) {
  logPrintf("metricSelector: numRequirements = %d, numGroups = %d\n",
            isize(*requirements), isize(*groups));
  logPrintf("    currentGroup: %d (pri = %d)\n", currentGroup,
            currentGroup->priority);
  logPrintf("    satisfied: %d\n", satisfied());

  for (int i = 0; i < isize(*groups); i++) {
    getGroup(i)->print();
  }
}
