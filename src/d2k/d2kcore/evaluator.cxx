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
//   $Id: evaluator.cxx,v 1.2 2003/01/03 22:14:40 xrayjones Exp $
//
// Change history:
//   $Log: evaluator.cxx,v $
//   Revision 1.2  2003/01/03 22:14:40  xrayjones
//   Fixed spurious warning
//
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.49  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.48  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.47  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <configuration.h>
#include <d2kSimulator.h>
#include <d2kDisplayHook.h>
#include <metric.h>
#include <evaluator.h>
#include <synDB.h>
//#include <matrixAux.h>
#include <paramParser.h>
//#include <cfgComponent.h>
//#include <dynamicLibs.h>
//#include <dynoInfluence.h>
//#include <dynoAux.h>

synDisplay *theSynDisplay = NULL;

DEFINE_CLASS_ID(evaluator);

evaluator::evaluator(void) { metricSpec.numMetrics = 0; }

evaluator::~evaluator(void) {
  int i;

  for (i = 0; i < isize(metrics); i++) {
    delete getMetric(i);
  }

  for (i = 0; i < isize(taskParamRecs); i++) {
    delete getTaskParam(i);
  }
}

int evaluator::readParams(const char *filename) {
  int retval = 1;

  int bombFlag = 0;
  int randomSeed;
  int foundEvContext = 0;
  int i;
  int nparams = 0;
  char str[200];
  const char *temp;

  retval &= d2kSimulator::readParams(filename);

  if (theSimParser.pushContext("evaluator")) {
    if (theSimParser.getInt("numTaskParams", nparams, 0)) {
      for (i = 0; i < nparams; i++) {
        taskParamRecord *rec = new taskParamRecord;

        sprintf(str, "taskParamComponentLabel%d", i);
        theSimParser.getString(str, temp, 1);
        if (temp && temp[0]) {
          rec->simCompName = copyString(temp);
        } else {
          rec->simCompName = NULL;
        }

        sprintf(str, "taskParamVariableName%d", i);
        if (!theSimParser.getString(str, temp, 0)) {
          logError("evaluator::readParams");
          logPrintf("  couldn't read %s\n", str);
          retval = 0;
        }

        rec->varName = copyString(temp);
        taskParamRecs.push_back(rec);
      }
    }
    theSimParser.popContext();
  }

  return retval;
}

int evaluator::postComponentCreationHook(void) {
  int i;
  int retval = 1;

  // resolve d2kComponent labels for task parameters

  for (i = 0; i < isize(taskParamRecs); i++) {
    taskParamRecord *rec = getTaskParam(i);
    if (rec->simCompName) {
      rec->c = getComponentByLabel(rec->simCompName);
      if (!rec->c) {
        if (verboseLevel >= SO_ERRORS) {
          logError("evaluator::createComponents");
          logPrintf("  Bad d2kComponentLabel %s for task parameter %d.\n",
                    rec->simCompName, i);
        }
        retval = 0;
      }
    }  // else task param is for the evaluator
  }

  return retval;
}

int evaluator::postCfgInitHook(void) {
  int retval = 1;
  int i;
  int j;

  if (display) display->setPauseState(display->startPaused);

  if (isize(taskParamRecs) > 0) {
    configuration *c = getCfg(0);
    if (isize(cfgs) > 1) {
      logWarning("evaluator::postCfgInitHook");
      logPrintf("  only using task parameters from first configuration.\n");
      logPrintf("  (task parameters haven't been completely fixed for\n");
      logPrintf("  multiple configurations)\n");
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("parsing task parameters\n");
    }
    if (!c->taskParams) {
      if (verboseLevel >= SO_ERRORS) {
        logError("evaluator::postCfgInitHook()");
        logPrintf("  no taskParams supplied.\n");
      }
      return 0;
    }
    if (isize(*c->taskParams) != isize(taskParamRecs)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("evaluator::init");
        logPrintf("  configuration has %d task vars\n", isize(*c->taskParams));
        logPrintf("  (should be %d)\n", isize(taskParamRecs));
      }
      return 0;
    }

    if (verboseLevel >= SO_INFO) {
      logPrintf("setting task parameters:\n");
    }
    std::vector<taskParamRecord *> compParams;

    for (i = -1; i < isize(d2kComponents); i++) {
      d2kComponent *dc;

      if (i == -1) {
        dc = NULL;  // params for evaluator
      } else {
        dc = getComponent(i);
      }

      compParams.clear();

      // get task params for this d2kComponent
      for (j = 0; j < isize(taskParamRecs); j++) {
        taskParamRecord *rec = getTaskParam(j);
        param *p = c->getTaskParam(j);
        if (rec->c == dc) {
          rec->p = p;
          if (verboseLevel >= SO_INFO) {
            logPrintf("  %s->%s = %g [ival = %d]\n", rec->simCompName,
                      rec->varName, p->val, p->ival);
          }
          compParams.push_back(rec);
        }
      }

      if (isize(compParams) > 0) {
        if (dc) {
          dc->setVariables(&compParams);
        } else {
          setVariables(&compParams);
        }
      }
    }
  }

  return retval;
}

int evaluator::createMetricsFromSpecs(void) {
  for (int i = 0; i < metricSpec.numMetrics; i++) {
    // see if metric has already been created
    int found = 0;

    int j;
    for (j = 0; j < isize(metrics); j++) {
      if (!strcmp(getMetric(j)->className(), metricSpec.specs[i].name)) {
        found = 1;
        break;
      }
    }
    if (found) {
      metricSpec.specs[i].idx = j;
    } else {
      metric *m = createMetricByName(metricSpec.specs[i].name);
      if (!m) {
        logError("evaluator::createMetricsFromSpecs");
        logPrintf("  couldn't create metric of type %s (metric #%d)\n",
                  metricSpec.specs[i].name, i);
        return 0;
      }
      m->lowLimit = metricSpec.specs[i].min;
      m->highLimit = metricSpec.specs[i].max;
      m->scale = metricSpec.specs[i].scale;
      m->verboseLevel = metricVerboseLevel;
      metrics.push_back(m);
      metricSpec.specs[i].idx = isize(metrics) - 1;
    }
  }

  return 1;
}

void evaluator::printMetrics(FILE *fp) {
  for (int i = 0; i < isize(metrics); i++) {
    if (getMetric(i)->isStateDependent()) {
      stateDependentMetric *m = (stateDependentMetric *)getMetric(i);
      fprintf(fp, "%s (%s) = %f\n", m->className(), metricModeName(m->mode),
              m->getVal());
    } else {
      metric *m = getMetric(i);
      fprintf(fp, "%s = %f\n", m->className(), m->getVal());
    }
  }
}

metric *evaluator::getMetricByType(const char *classname) {
  for (int i = 0; i < isize(metrics); i++) {
    metric *m = metrics[i];
    if (!strcmp(classname, m->className())) {
      return m;
    }
  }
  return NULL;
}

evaluator *evaluator::createEvaluatorFromFile(const char *fname) {
  evaluator *ev = NULL;

  d2kSimulator *sim = d2kSimulator::createD2kSimulatorFromFile(fname);

  if (!sim) {
    logError("evaluator::createEvaluatorFromFile");
    logPrintf("  couldn't create evaluator!\n");
    return NULL;
  }

  if (IS_OF_TYPE(sim, evaluator, 1)) {
    ev = (evaluator *)sim;
  } else {
    logError("evaluator::createEvaluatorFromFile");
    logPrintf("  an evaluator (not just a d2kSimulator) must be\n");
    logPrintf("  specified in the p-file\n");
    delete sim;
    return 0;
  }

  return ev;
}
