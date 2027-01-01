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

thread_local synDisplay *theSynDisplay = NULL;

DEFINE_CLASS_ID(evaluator);

evaluator::evaluator(void) { metricSpec.numMetrics = 0; }

int evaluator::readParams(const char *filename) {
  int retval = 1;

  int bombFlag = 0;
  int randomSeed;
  int foundEvContext = 0;
  int i;
  int nparams = 0;

  retval &= d2kSimulator::readParams(filename);

  if (theSimParser.pushContext("evaluator")) {
    nparams = theSimParser.numElements("taskParams", "numTaskParams");
    for (i = 0; i < nparams; i++) {
      theSimParser.pushElement("taskParams", i);
      taskParamRecord *rec = new taskParamRecord;
      theSimParser.getString("component", rec->simCompName, 1);
      if (!theSimParser.getString("variable", rec->varName)) retval = 0;
      taskParamRecs.emplace_back(rec);
      theSimParser.popContext();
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
    if (!rec->simCompName.empty()) {
      rec->c = getComponentByLabel(rec->simCompName.c_str());
      if (!rec->c) {
        if (verboseLevel >= SO_ERRORS) {
          logError("evaluator::createComponents");
          logPrintf("  Bad d2kComponentLabel %s for task parameter %d.\n",
                    rec->simCompName.c_str(), i);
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
        if (!rec->c && !rec->simCompName.empty()) {
          logError("evaluator::postCfgInitHook");
          logPrintf("  the component %s of a task parameter wasn't found: is\n",
                    rec->simCompName.c_str());
          logPrintf("  evaluator::postComponentCreationHook() called?\n");
          return 0;
        }
        if (rec->c == dc) {
          rec->p = p;
          if (verboseLevel >= SO_INFO) {
            logPrintf("  %s->%s = %g [ival = %d]\n", rec->simCompName.c_str(),
                      rec->varName.c_str(), p->val, p->ival);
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

int evaluator::readMetricSpecs(const char *pmFilename) {
  metricSpec.numMetrics = 0;
  paramParser parser;
  if (!d2kParseFile(&parser, pmFilename)) {
    logError("evaluator::readMetricSpecs");
    logPrintf("  couldn't parse PM parameter file %s\n", pmFilename);
    return 0;
  }
  parser.pushContext("populationManager");
  const int numMetrics = parser.numElements("metrics", "numMetrics");
  if (numMetrics > metricSpecifierList::MAX) {
    logError("evaluator::readMetricSpecs");
    logPrintf("  %s has %d metrics, but at most %d work\n", pmFilename,
              numMetrics, metricSpecifierList::MAX);
    return 0;
  }
  for (int i = 0; i < numMetrics; i++) {
    parser.pushElement("metrics", i);
    if (!metricSpec.specs[i].readParams(&parser)) {
      logError("evaluator::readMetricSpecs");
      logPrintf("  error in metric %d of %s\n", i, pmFilename);
      return 0;
    }
    parser.popContext();
  }
  metricSpec.numMetrics = numMetrics;
  return 1;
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
      metrics.emplace_back(m);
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
    metric *m = getMetric(i);
    if (!strcmp(classname, m->className())) {
      return m;
    }
  }
  return NULL;
}

std::unique_ptr<evaluator> evaluator::createEvaluatorFromFile(
    const char *fname) {
  std::unique_ptr<d2kSimulator> sim =
      d2kSimulator::createD2kSimulatorFromFile(fname);

  if (!sim) {
    logError("evaluator::createEvaluatorFromFile");
    logPrintf("  couldn't create evaluator!\n");
    return NULL;
  }

  if (!IS_OF_TYPE(sim, evaluator, 1)) {
    logError("evaluator::createEvaluatorFromFile");
    logPrintf("  an evaluator (not just a d2kSimulator) must be\n");
    logPrintf("  specified in the p-file\n");
    return NULL;
  }

  return std::unique_ptr<evaluator>(static_cast<evaluator *>(sim.release()));
}
