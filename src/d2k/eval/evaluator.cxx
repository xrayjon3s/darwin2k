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

#include <evlocal.h>   
#pragma hdrstop


#include <time.h>
#include <synDB.h>
#include <matrixAux.h>
#include <paramParser.h>
#include <collision.h>
#include <cfgComponent.h>
#include <dynamicLibs.h>
#include <dynoInfluence.h>
#include <dynoAux.h>
#include <evUpdateHook.h>

paramParser EVparser;

synDisplay *theSynDisplay = NULL;

DEFINE_CLASS_ID(evaluator);
DEFINE_CLASS_ID(evUpdateHook);
DEFINE_CLASS_ID(postAccelHook);

evaluator::evaluator(void) {
  cfg = NULL;
  ds = NULL;
  maxRealtime = 30.0;
  startPaused = 0;
  verboseLevel = SO_WARNINGS;
  gravity = triple(0, 0, 0);
  useDisplay = 1; 
  useGravity = 1;
  useDynamicSimulation = 0;
  gravityInfluence = NULL;
}

evaluator::~evaluator(void) {
  extern void freeSVDList(void);
  freeSVDList();

  int i;
  for (i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (c->label) delete [] c->label;
    delete c;
  } 

  for (i = 0; i < metrics.n; i++) {
    delete getMetric(i);
  }

  for (i = 0; i < taskParamRecs.n; i++) {
    delete getTaskParam(i);
  }

  if (ds) delete ds;
}

void evaluator::resetTimer(void) {
  startSecs = (unsigned long)getSecs();
}

int evaluator::dynoCleanup(void) {
  if (ds) delete ds;
  gravityInfluence = NULL;
  ds = NULL;

  return 1;
}

int evaluator::checkTimeout(void) {
  if (usingDisplay() || maxRealtime < 0) return 0;

  if (getSecs() - startSecs > maxRealtime) return 1;
  return 0;
}

int evaluator::readParams(const char *filename) {
  int retval = 1;

  int bombFlag = 0;
  int randomSeed;

  EVparser.pushContext("evaluator");

  if (!EVparser.GET_INT(useDynamicSimulation)) {
    logError("evaluator::readParams");
    logPrintf("  useDynamicSimulation (int) must be specified.\n");
    retval = 0;
  }
  EVparser.GET_DOUBLE(maxRealtime);
  EVparser.GET_INT(startPaused);
  EVparser.GET_DOUBLE(dt);
  EVparser.GET_DOUBLE(simTimeout);
  EVparser.QGET_INT(verboseLevel);
  EVparser.QGET_INT(lowDetailTubeNumSides);
  EVparser.QGET_INT(useGravity);
  if (useGravity) {
    if (!EVparser.QGET_TRIPLE(gravity)) {
      logError("evaluator::readParams");
      logPrintf("  no gravity specified; add 'int useGravity = 0' if no\n");
      logPrintf("  gravity is desired.\n");
      retval = 0;
    }
  }
  if (EVparser.QGET_INT(randomSeed)) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("random seed: %d\n", randomSeed);
    }
    srand48(randomSeed);
  }

  EVparser.getInt("bombOnError", bombFlag, 1);
  setBombOnError(bombFlag);
  bombFlag = 0;
  EVparser.getInt("bombOnWarning", bombFlag, 1);
  setBombOnWarning(bombFlag);

  if (usingDisplay()) {
    retval &= parseDisplayVariables(&EVparser);
  }
  EVparser.popContext();

  return retval;
}

int evaluator::init(configuration *Cfg) {
  int i;
  int retval = 1;
  cfg = Cfg;
  setPauseState(startPaused);

  if (!ds) ds = new dynamicSystem;

  if (EVparser.pushContext("dynamicSystem")) {
    if (!ds->readParams(&EVparser)) {
      logError("evaluator::init");
      logPrintf("  dynamicSystem::readParams() failed (see messages above)\n");
      retval = 0;
    }
    EVparser.popContext();
  }

  if (useDynamicSimulation) {
    ds->setMode(dynamicSystem::DYNAMIC);
  } else {
    ds->setMode(dynamicSystem::KINEMATIC);
  }

  // ds keeps track of & frees the evUpdateHook
  ds->addObject(new evUpdateHook(this));
  
  if (useGravity) {
    gravityInfluence = new uniformField(gravity);
    ds->addObject(gravityInfluence);
  }
  
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("entering evaluator::init().\n");
  } 
  if (!cfg->init(ds)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("evaluator::init()");
      logPrintf("  configuration::init() failed.\n");
    }
    return 0;
  }

  if (verboseLevel >= SO_INFO) {
    printComponents(cfg);
    printLimits(cfg);
  }

  for (i = 0; i < evComponents.n; i++) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("calling evComponent::init for %s %s\n", 
	     getEvComponent(i)->className(),
	     getEvComponent(i)->label);
    }
    if (!getEvComponent(i)->init(cfg)) {
      logError("evaluator::init");
      logPrintf("  init failed for evComponent %d (class %s, label %s)\n",
		i, getEvComponent(i)->className(), 
		getEvComponent(i)->label);
      return 0;
    }
  }

  if (taskParamRecs.n > 0) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("parsing task parameters\n");
    }
    if (!cfg->taskParams) {
      if (verboseLevel >= SO_ERRORS) {
	logError("evaluator::init()");
	logPrintf("  no taskParams supplied.\n");
      }
      return 0;
    }
    if (cfg->taskParams->n != taskParamRecs.n) {
      if (verboseLevel >= SO_ERRORS) {
	logError("evaluator::init");
	logPrintf("  configuration has %d task vars\n", cfg->taskParams->n);
	logPrintf("  (should be %d)\n", taskParamRecs.n);
      }
      return 0;
    }

    if (verboseLevel >= SO_INFO) {
      logPrintf("setting task parameters:\n");
    }
    ptrList compParams(taskParamRecs.n);

    for (i = -1; i < evComponents.n; i++) {
      evComponent *c;

      if (i == -1) {
	c = NULL;  // params for evaluator
      } else {
	c = getEvComponent(i);
      }

      compParams.clear();

      // get task params for this evComponent
      for (int j = 0; j < taskParamRecs.n; j++) {
	taskParamRecord *rec = getTaskParam(j);
	param *p = cfg->getTaskParam(j);
	if (rec->c == c) {
	  rec->p = p;
	  if (verboseLevel >= SO_INFO) {
	    logPrintf("  %s->%s = %g [ival = %d]\n", rec->evCompName,
		   rec->varName, p->val, p->ival);
	  }
	  compParams.addPtr(rec);
	}
      }

      if (compParams.n > 0) {
	if (c) {
	  c->setVariables(&compParams);
	} else {
	  setVariables(&compParams);
	}
      }
    }
  }

  retval &= cfg->initComponents();

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("finished evaluator::init().\n");
  }

  return retval;
}

int evaluator::cleanup(void) {
  int i;
  int retval = 1;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("evaluator::cleanup\n");
  }

  for (i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  calling %s (%s)->cleanup\n", c->label, c->className());
    }
    retval &= c->cleanup();
  }

  if (!retval) {
    if (verboseLevel >= SO_ERRORS) {
      logError("evaluator::cleanup");
      logPrintf("  one or more evComponents returned 0 after cleanup().\n");
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  finished evaluator::cleanup\n");
  }

  return retval;
}

int evaluator::addEvComponent(evComponent *c) {
  evComponents.addPtr(c); 
  return 1;
}

int evaluator::initializeComponents(paramParser &p) {
  int i, numComponents, enabled;
  char str[200];
  const char *componentClass;
  const char *componentLabel;
  int retval = 1;

  p.pushContext("evaluator");
  p.GET_INT(numComponents);

  // before initializing components, we need to read the task
  // parameter descriptions
  int numTaskParams;
  p.GET_INT(numTaskParams);

  for (i = 0; i < numTaskParams; i++) {
    const char *temp;
    sprintf(str, "taskParamComponentLabel%d", i);
    taskParamRecord *rec = new taskParamRecord;
    if (p.getString(str, temp, 1)) {
      rec->evCompName = copyString(temp);
    } else {
      if (verboseLevel >= SO_INFO) {
	logPrintf("taskParam%d is for evaluator.\n", i);
      }
      rec->evCompName = NULL;
    }

    sprintf(str, "taskParamVariableName%d", i);
    if (p.getString(str, temp)) {
      rec->varName = copyString(temp);
    } else { 
      rec->varName = copyString("ERROR");
      retval = 0;
    }
    taskParamRecs.addPtr(rec);
  }
  
  int newEvComponentSpec = 1;
  p.QGET_INT(newEvComponentSpec);
  for (i = 0; i < numComponents; i++) {
    evComponent *c;
    if (newEvComponentSpec) {
      sprintf(str, "evComponent%d", i);
      if (!p.pushContext(str)) {
	logError("evaluator::initializeComponents");
	logPrintf("  no context %s\n", str);
	retval = 0;
	continue;
      }
      if (!p.getString("class", componentClass)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("evaluator::initializeComponents");
	  logPrintf("  couldn't read class for evComponent%d\n", i);
	}
	retval = 0;
	continue;
      }      
    } else {
      ////////////////////////////////////////
      // read class name of ith evComponent, 
      // e.g. evComponent_2 = "path";
      ////////////////////////////////////////

      sprintf(str, "evComponent_%d", i);
      if (!p.getString(str, componentClass)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("evaluator::initializeComponents");
	  logPrintf("  couldn't read %s\n", str);
	}
	retval = 0;
	continue;
      }

      ////////////////////////////////////////
      // now parse the variables in the section 
      // labelled "<classname><i>", e.g. "path_2"
      ////////////////////////////////////////
      sprintf(str, "%s_%d", componentClass, i);
      p.pushContext(str);
    }
    // at this point, we've read the evComponent class and parsed its variables

    enabled = 1;
    p.QGET_INT(enabled);
    if (enabled) {
      ////////////////////////////////////////
      // create and initialize the component
      ////////////////////////////////////////

      componentLabel = NULL;
      p.getString("label", componentLabel, 1);
      
      // create the component by classname
      c = createEvComponentByName(componentClass);
      if (!c) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("evaluator::initializeComponents");
	  logPrintf("  Unable to create evComponent %s\n", str);
	}
	return 0;
      }
      c->ev = this;
      if (verboseLevel >= SO_INFO) {
	logPrintf("created evComponent %s\n", componentClass);
      }

      c->label = copyString(componentLabel);  
      if (!c->label) {
	sprintf(str, "evComponent%d", i);
	c->label = copyString(str);
      }
      c->objectID = i;  // allows specific objects to be referred to later
      int componentRetval = c->readParams(&p);
      retval &= componentRetval;
      if (!componentRetval && verboseLevel >= SO_ERRORS) {
	logError("evaluator::initializeComponents");
	logPrintf("  %s->readParams() returned 0.\n", c->label ? c->label :
	       c->className());
      }
      evComponents.addPtr(c);
    }
  }
  
  p.popContext();

  if (retval) {
    for (i = 0; i < evComponents.n; i++) {
      evComponent *c = getEvComponent(i);
      int componentRetval = c->evInit(this); 
      if (!componentRetval && verboseLevel >= SO_ERRORS) {
	logError("evaluator::initializeComponents");
	logPrintf("  %s->evInit() returned 0.\n", c->label ? c->label :
		  c->className());
      }
      retval &= componentRetval;
    }
  }

  if (!retval) {
    if (verboseLevel >= SO_ERRORS) {
      logPrintf("evaluator::initializeComponents() failed (see above).\n");
    }
  }

  // resolve evComponent labels for task parameters

  for (i = 0; i < taskParamRecs.n; i++) {
    taskParamRecord *rec = getTaskParam(i);
    if (rec->evCompName) {
      rec->c = getEvComponentByLabel(rec->evCompName);
      if (!rec->c) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("evaluator::initializeComponents");
	  logPrintf("  Bad evComponentLabel %s for task parameter %d.\n",
		 rec->evCompName, i);
	}
	retval = 0;
      }
    } // else task param is for the evaluator
  }

  if (retval) retval &= postComponentInit();

  return retval;
}

int evaluator::update(int &violated, int shortCircuit) { 
  int retval = 1;
  int cviolated;

  violated = 0;

  cfg->updateConstraintDynamicValues();
  if (!cfg->updateComponents(violated)) {
    logError("evaluator::update");
    logPrintf("  configuration::updateComponents() failed\n");
    return 0;
  }
  if (shortCircuit && violated < 0) {
    violated = -1;
    return 1;
  }

  for (int i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (c->active) retval &= c->update(cviolated);
    if (cviolated < 0) {
      violated = -1;
      if (shortCircuit) return retval;
    } else if (cviolated > 0) violated = 1;
  }

  return retval;
}

evaluator *evaluator::createEvaluatorFromFile(const char *pfilename) {
  const char *evalType;

  if (!d2kParseFile(&EVparser, pfilename)) {
    logError("evaluator::createEvaluatorFromFile");
    logPrintf("error(s) while parsing %s\n", pfilename);
    return NULL;
  }

  if (!loadDynamicLibs(&EVparser, INITIALIZE_EVAL_TYPES)) {
    logWarning("evaluator::createEvaluatorFromFile");
    logPrintf("  Couldn't load dynamic libraries\n");
    logPrintf("  (This may be OK, but any unknown classes\n");
    logPrintf("  that may occur later are probably caused\n");
    logPrintf("  by this.)\n");
  }

  if (EVparser.GET_STRING(evalType)) {
    evaluator *ev = createEvaluatorByName(evalType);
    if (!ev) {
      logPrintf("\n\n***************************************************\n");
      logError("evaluator::createEvaluatorFromFile");
      logPrintf("couldn't create evaluator of type '%s'\n", evalType);
      logPrintf("- Check for errors messages above from loadDynamicLibs()\n");
      logPrintf("- Make sure the correct dynamic library is specifed\n");
      logPrintf("  in the 'library' section of %s\n", pfilename);
      logPrintf("- This could also be caused by a typo in the value of\n");
      logPrintf("  the variable 'evalType' in %s\n", pfilename);
      logPrintf("*******************************************************\n\n");
      return NULL;
    }
    if (!ev->readParams(pfilename)) {
      logError("evaluator::createEvaluatorFromFile");
      logPrintf("%s::readParams failed\n", ev->className());
      delete ev;
      return NULL;
    }
    if (!ev->initializeComponents(EVparser)) {
      delete ev;
      return NULL;
    }
    return ev;
  }
  return NULL;
}

int evaluator::initializeAll(const char *pfilename) {
  if (!EVparser.parseFile(pfilename)) {
    logError("evaluator::initializeAll");
    logPrintf("error(s) while parsing %s\n", pfilename);
    return 0;
  }

  int retval = readParams(pfilename);
  retval &= initializeComponents(EVparser);
  return retval;
}

evComponent *evaluator::getEvComponentByLabel(const char *label) { 
  for (int i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (c->label && !strcmp(c->label, label)) return c;
  }
  return NULL;
}

evComponent *evaluator::getEvComponentByClassID(int classID, int derivedOk) {
  for (int i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (c->isOfType(classID, derivedOk)) return c;
  }
  return NULL;
}


int evaluator::getEvComponentsByClassID(int classID, ptrList *l, 
					int derivedOk) {
  l->clear();
  for (int i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (c->isOfType(classID, derivedOk)) l->addPtr(c);
  }
  return l->n;
}

int evaluator::createMetricsFromSpecs(void) {
  for (int i = 0; i < metricSpec.numMetrics; i++) {
    // see if metric has already been created
    int found = 0;

    int j;
    for (j = 0; j < metrics.n; j++) {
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
      metrics.addPtr(m);
      metricSpec.specs[i].idx = metrics.n-1;
    }
  }
}

void evaluator::printMetrics(FILE *fp) {
  for (int i = 0; i < metrics.n; i++) { 
    if (getMetric(i)->isStateDependent()) {
      stateDependentMetric *m = (stateDependentMetric *)getMetric(i);
      fprintf(fp, "%s (%s) = %f\n", m->className(), 
	     metricModeName(m->mode), m->getVal());
    } else {
      metric *m = getMetric(i);
      fprintf(fp, "%s = %f\n", m->className(), m->getVal());
    }
  }
}

metric *evaluator::getMetricByClassName(const char *classname) {
  for (int i = 0; i < metrics.n; i++) {
    metric *m = (metric *)(metrics.list[i]);
    if (!strcmp(classname, m->className())) {
      return m;
    }
  }
  return NULL;
}
