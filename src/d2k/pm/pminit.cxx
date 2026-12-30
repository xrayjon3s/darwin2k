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
//   $Id: pminit.cxx,v 1.22 2003/01/07 17:42:11 xrayjones Exp $
//
// Change history:
//   $Log: pminit.cxx,v $
//   Revision 1.22  2003/01/07 17:42:11  xrayjones
//   Fixed uninitialized read
//
//   Revision 1.21  2002/07/26 14:01:17  xrayjones
//   UPdated
//
//   Revision 1.20  2002/01/30 03:55:53  xrayjones
//   Lots of changes
//
//   Revision 1.19  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <dynamicLibs.h>
#include <synDB.h>
#include <parseCfg.h>
#include <paramParser.h>
#include <pm.h>
#include <genOps.h>
#include <pdb.h>
#include <df.h>
#include <req.h>
#include "df_grammar.h"
#include <cfgFilter.h>
#include <time.h>

static paramParser parser;
const char *popFilename;

void setDefaults(pmParameters *params) {
  // these are things that aren't specified in all .p files
  params->logInterval = -1;
  params->readFitness = 1;  // not all .p files specify it
  params->debugLimit = -1;
  params->minLimit = -1;
  params->advLimit = -1;
  params->reuseEmbryos = 0;
  params->logPopulation = 1;
  params->readPopulation = 0;
  params->logAllOptimalSets = 0;
  params->useAdaptiveMutation = 0;
  params->adaptiveMutationTimeConstant = 10.0;
  params->doSubgraphFixing = 1;
  params->fillAtStartOfGroup = 1;
  params->stopAtMax = 0;
  params->maxMutationP = 0.2;

  // these things are specified in existing .p files, but it'd be nice
  // not to have to specify them
  params->popSize = 100;
  params->initPopSize = 2000;
  params->maxIndividuals = 60000;
  params->stageLimit = 20000;
  params->evaluateIndividual = -1;
  params->reevaluatePopulation = 0;
  params->saveAfterDecimation = 1;
  params->saveAndQuitAfterCreation = 0;
  params->creationTimeout = params->initPopSize * 10;
  params->optimalLogInterval = params->popSize;
  params->cpXoverRate = 0.1;
  params->xoverRate = 0.7;
  params->paramXoverRate = 0.15;

  params->paramMutationRate = 0.02;
  params->attMutationRate = 0.01;
  params->replacementRate = 0.01;
  params->insertionRate = 0.01;
  params->deletionRate = 0.01;
  params->permutationRate = 0.01;

  params->commTimeout = 300;
}

int readParameters(pmParameters *params) {
  int retval = 1;
  int randomSeed = -1;

  params->useDisplay = 1;

  parser.getInt("useDisplay", params->useDisplay, 1);

  if (parser.GET_INT(randomSeed)) {
    if (randomSeed > 0) {
      logPrintf("Using random seed: %d\n", randomSeed);
    } else {
      logPrintf("Seeding random number generator from time.\n");
      randomSeed = time(NULL);
      logPrintf("Using random seed: %d\n", randomSeed);
    }
    srand48(randomSeed);
  }  // else no seed is used

  parser.getInt("popSize", params->popSize);
  parser.getInt("initPopSize", params->initPopSize);
  parser.getInt("maxIndividuals", params->maxIndividuals);
  parser.getInt("stageLimit", params->stageLimit);
  parser.getInt("advLimit", params->advLimit, 1);

  if (!parser.getInt("numMetrics", params->numMetrics)) {
    logError("readParameters");
    logPrintf("  int numMetrics must be specified in p-file\n");
    retval = 0;
  }
  if (!parser.getInt("numTaskParams", params->numTaskParams)) {
    logError("readParameters");
    logPrintf("  int numTaskParams must be specified in p-file\n");
    retval = 0;
  }

  parser.getDouble("maxMutationP", params->maxMutationP, 1);
  parser.getDouble("runTime", params->runTime);
  parser.getInt("readPopulation", params->readPopulation);
  if (params->readPopulation) {
    if (!parser.GET_STRING(popFilename)) {
      logError("readParameters");
      logPrintf("  couldn't read popFilename from .p file.\n");
      retval = 0;
    } else
      popFilename = copyString(popFilename);
  }

  parser.getInt("readFitness", params->readFitness);
  parser.getInt("reevaluatePopulation", params->reevaluatePopulation);
  parser.getInt("evaluateIndividual", params->evaluateIndividual);
  parser.getInt("saveAfterDecimation", params->saveAfterDecimation);
  parser.getInt("saveAndQuitAfterCreation", params->saveAndQuitAfterCreation);
  params->creationTimeout = params->initPopSize * 10;
  parser.getInt("creationTimeout", params->creationTimeout);
  parser.getInt("debugLimit", params->debugLimit);
  parser.getInt("minLimit", params->minLimit);
  parser.getInt("doSubgraphFixing", params->doSubgraphFixing);
  parser.getInt("fillAtStartOfGroup", params->fillAtStartOfGroup);

  params->optimalLogInterval = params->popSize;
  parser.getInt("logPopulation", params->logPopulation);
  parser.getInt("logAllOptimalSets", params->logAllOptimalSets);
  parser.getInt("optimalLogInterval", params->optimalLogInterval);
  parser.getInt("logInterval", params->logInterval);
  parser.getInt("useAdaptiveMutation", params->useAdaptiveMutation);
  parser.getInt("reuseEmbryos", params->reuseEmbryos);
  parser.getInt("stopAtMax", params->stopAtMax);
  parser.getInt("commTimeout", params->commTimeout);

  parser.getDouble("cpXoverRate", params->cpXoverRate);
  parser.getDouble("xoverRate", params->xoverRate);
  parser.getDouble("paramXoverRate", params->paramXoverRate);

  if (params->useAdaptiveMutation) {
    params->adaptiveMutationTimeConstant = 5;
    parser.getDouble("adaptiveMutationTimeConstant",
                     params->adaptiveMutationTimeConstant);
  }
  parser.getDouble("paramMutationRate", params->paramMutationRate);
  parser.getDouble("attMutationRate", params->attMutationRate);
  parser.getDouble("replacementRate", params->replacementRate);
  parser.getDouble("insertionRate", params->insertionRate);
  parser.getDouble("deletionRate", params->deletionRate);
  parser.getDouble("permutationRate", params->permutationRate);

  if (!retval) {
    logError("readParameters");
    logPrintf("  error reading one or more parameters.\n");
  }
  return retval;
}

int readComponents(pmObject *obj, const char *pmFilename) {
  int retval = 1;
  int i = 0;
  const char *componentType;
  char name[80];

  sprintf(name, "pmComponent%d", i);
  for (i = 1; parser.pushContext(name); i++) {
    printf("parsed %s for component %s\n", pmFilename, name);
    int enabled = 1;
    parser.QGET_INT(enabled);
    if (enabled) {
      if (!parser.GET_STRING(componentType)) {
        logError("readComponents");
        logPrintf("  couldn't read componentType for pmComponent %d\n", i);
        return 0;
      }

      pmComponent *filter = createPmComponentByName(componentType);
      if (!filter) {
        logError("readComponents");
        logPrintf("unknown pmComponent class %s\n", componentType);
        return 0;
      }
      printf("created filter %s\n", componentType);
      retval &= filter->readParams(&parser);

      obj->filters->emplace_back(filter);
    }
    // set up name for next iteration
    sprintf(name, "pmComponent%d", i);
    fflush(stdout);
    parser.popContext();
  }

  if (!retval) {
    logError("readComponents");
    logPrintf("  readComponents() failed.\n");
  }
  return retval;
}

int readMetrics(pmObject *obj, const char *pmFilename) {
  int i, mode;
  char paramName[80];
  const char *funcName;
  int newMetricSpec = 1;
  int reqStartGroup = 0;
  int retval = 1;

  obj->metrics.numMetrics = obj->params.numMetrics;

  obj->pdb->selectionMode = populationDB::req;
  parser.getEnum("selectionMode", obj->pdb->selectionMode);

  parser.QGET_INT(newMetricSpec);
  parser.QGET_INT(reqStartGroup);

  switch (obj->pdb->selectionMode) {
    case populationDB::weightedSum:
      logPrintf("Using weighted sum.\n");
      // the following call is necessary for FDF stuff
      dfStatement::setContext(obj->pdb, obj->params.numMetrics, NULL, NULL);
      break;
    case populationDB::mdf:
      parser.getString("mdfFilename", funcName);
      if (funcName) {
        dfStatement::setContext(obj->pdb, obj->params.numMetrics, NULL, NULL);
        if (!parseMdfFile(funcName)) {
          logError("readMetrics");
          logPrintf("  error parsing mdf file.\n");
          exit(-1);
        } else
          dfStatement::theMDF->print();
      } else {
        logError("readMetrics");
        logPrintf("  Couldn't read parameter mdfFilename.\n");
        exit(-1);
      }
      break;
    case populationDB::cdf:
      funcName = NULL;
      parser.getString("cdfFilename", funcName);
      if (funcName) {
        dfStatement::setContext(obj->pdb, obj->params.numMetrics, NULL, NULL);
        if (!parseCdfFile(funcName)) {
          logError("readMetrics");
          logPrintf("  error parsing cdf file.\n");
          exit(-1);
        } else
          dfStatement::theCDF->print();
      } else {
        logError("readMetrics");
        logPrintf("  Couldn't read parameter cdfFilename.\n");
        exit(-1);
      }
      break;
  }

  if (obj->pdb->selectionMode != populationDB::req) {
    // need to get FDF file
    funcName = NULL;
    parser.getString("fdfFilename", funcName);
    if (funcName) {
      if (!parseFdfFile(funcName)) {
        logError("readMetrics");
        logPrintf("  error parsing fdf file %s.\n", funcName);
        exit(-1);
      } else
        dfStatement::theFDF->print();
    } else {
      logWarning("readMetrics");
      logPrintf("  Warning: no FDF file specified.\n");
    }
  }

  if (newMetricSpec) {
    logPrintf("using new metric specification format.\n");
  } else {
    logPrintf("using old metric specification format.\n");
  }

  // now parse the metric info; this may require re-parsing the .p file
  for (i = 0; i < obj->params.numMetrics; i++) {
    if (newMetricSpec) {
      //
      // use new format
      //
      sprintf(paramName, "metric%d", i);
      retval &= parser.pushContext(paramName);

      retval &= parser.getString("name", funcName);
      strcpy(obj->metrics.specs[i].name, funcName);

      retval &= parser.GET_ENUM(mode);
      if (mode < stateDependentMetric::MIN)
        mode = stateDependentMetric::MIN;
      else if (mode > stateDependentMetric::INTEGRAL) {
        mode = stateDependentMetric::INTEGRAL;
      }

      retval &= parser.getDouble("min", obj->metrics.specs[i].min);
      retval &= parser.getDouble("max", obj->metrics.specs[i].max);

      //
      // try to read afdi
      //
      double afdi;
      if (parser.QGET_DOUBLE(afdi)) {
        // scale = ln(2)/afdi;
        obj->metrics.specs[i].scale = 0.69315 / afdi;
      } else if (!parser.getDouble("scale", obj->metrics.specs[i].scale)) {
        logError("readMetrics");
        logPrintf("  error parsing pm file %s:\n", pmFilename);
        logPrintf("  couldn't read scale or afdi for metric %d\n", i);
        retval = 0;
      }

      if (obj->pdb->selectionMode == populationDB::req) {
        retval &= parser.getInt("priority", obj->metrics.specs[i].priority);

        retval &= parser.getString("op", funcName);

        if (!strcmp(funcName, ">"))
          obj->metrics.specs[i].op = GT;
        else if (!strcmp(funcName, ">="))
          obj->metrics.specs[i].op = GTE;
        else if (!strcmp(funcName, "<"))
          obj->metrics.specs[i].op = LT;
        else if (!strcmp(funcName, "<="))
          obj->metrics.specs[i].op = LTE;
        else if (!strcmp(funcName, "=="))
          obj->metrics.specs[i].op = EQ;
        else if (!strcmp(funcName, "!="))
          obj->metrics.specs[i].op = NE;
        else if (!strcmp(funcName, "NOP"))
          obj->metrics.specs[i].op = NOP;

        if (obj->metrics.specs[i].op != NOP) {
          retval &= parser.getDouble("thresh",
                                     obj->metrics.specs[i].acceptanceThresh);
        } else
          obj->metrics.specs[i].acceptanceThresh = 0.0;
      }
      parser.popContext();
    } else {
      //
      // use old format
      //
      sprintf(paramName, "metricName%d", i);
      retval &= parser.getString(paramName, funcName);
      strcpy(obj->metrics.specs[i].name, funcName);

      sprintf(paramName, "metricMode%d", i);
      retval &= parser.getEnum(paramName, mode);
      if (mode < stateDependentMetric::MIN)
        mode = stateDependentMetric::MIN;
      else if (mode > stateDependentMetric::INTEGRAL) {
        mode = stateDependentMetric::INTEGRAL;
      }
      sprintf(paramName, "metricMin%d", i);
      retval &= parser.getDouble(paramName, obj->metrics.specs[i].min);

      sprintf(paramName, "metricMax%d", i);
      retval &= parser.getDouble(paramName, obj->metrics.specs[i].max);

      sprintf(paramName, "metricScale%d", i);
      retval &= parser.getDouble(paramName, obj->metrics.specs[i].scale);

      sprintf(paramName, "metricWt%d", i);
      retval &= parser.getDouble(paramName, obj->pdb->metricWt[i]);

      if (obj->pdb->selectionMode == populationDB::req) {
        sprintf(paramName, "metricPriority%d", i);
        retval &= parser.getInt(paramName, obj->metrics.specs[i].priority);

        sprintf(paramName, "metricOp%d", i);
        retval &= parser.getString(paramName, funcName);

        if (!strcmp(funcName, ">"))
          obj->metrics.specs[i].op = GT;
        else if (!strcmp(funcName, ">="))
          obj->metrics.specs[i].op = GTE;
        else if (!strcmp(funcName, "<"))
          obj->metrics.specs[i].op = LT;
        else if (!strcmp(funcName, "<="))
          obj->metrics.specs[i].op = LTE;
        else if (!strcmp(funcName, "=="))
          obj->metrics.specs[i].op = EQ;
        else if (!strcmp(funcName, "!="))
          obj->metrics.specs[i].op = NE;
        else if (!strcmp(funcName, "NOP"))
          obj->metrics.specs[i].op = NOP;

        if (obj->metrics.specs[i].op != NOP) {
          sprintf(paramName, "metricThresh%d", i);
          retval &= parser.getDouble(paramName,
                                     obj->metrics.specs[i].acceptanceThresh);
        } else
          obj->metrics.specs[i].acceptanceThresh = 0.0;
      }
    }

    obj->metrics.specs[i].mode = (stateDependentMetric::statMode)mode;
    obj->metrics.specs[i].idx = 0;
  }

  if (!retval) {
    logError("readMetrics");
    logPrintf("error(s) parsing metric specifcations.  Make sure\n");
    logPrintf("  newMetricSpec is set correctly.\n");
    return 0;
  }

  // if using RP, need to initialize metric selector
  if (obj->pdb->selectionMode == populationDB::req) {
    obj->pdb->selector = new metricSelector(&obj->metrics);
    if (reqStartGroup > 0) {
      logPrintf("Automatically advancing to requirement group %d\n",
                reqStartGroup);
    }
    for (i = 0; i < reqStartGroup; i++) {
      obj->pdb->selector->moveToNext();
    }
  }

  //
  // initialize metrics
  //
  for (i = 0; i < obj->params.numMetrics; i++) {
    obj->pdb->metricWt[i] = 1.0;
    metric *m = createMetricByName(obj->metrics.specs[i].name);
    obj->pdb->metricSense[i] = m->biggerIsBetter();
    delete m;
  }

  if (!retval) {
    logError("readMetrics");
    logPrintf("  readMetrics() failed.\n");
  }
  return retval;
}

int readEvalInitData(pmObject *obj) {
  evaluatorInitData *data = &obj->evData;
  const char *temp;
  int retval = 1;

  parser.getString("evalType", temp);
  strcpy(data->evalType, temp);

  retval &= parser.getString("evalParamFile", temp);
  strcpy(data->evalParamFile, temp);

  if (!retval) {
    logError("readEvalInitData");
    logPrintf("  couldn't read evalType and/or evalParamFile.\n");
  }

  return retval;
}

int readEmbryos(const char *fname,
                std::vector<std::unique_ptr<configuration>> *embryos,
                componentDB *compDB, int numTaskParams) {
  FILE *fp = fopen(fname, "r");
  configuration *cfg;
  int retval = 1;
  int i;

  if (!fp) {
    logError("readEmbryos");
    logPrintf("  Couldn't open embryo file %s\n", fname);
    exit(-1);
  }

  while ((cfg = readConfigurationFile(fp, compDB).release())) {
    logPrintf("read configuration:\n");
    writeCfg(cfg, stdout);
    cfg->id = getNextCfgId();
    if (numTaskParams > 0) {
      if ((cfg->taskParams = readParameterList(fp, numTaskParams))) {
        printf("%d task params:\n", isize(*cfg->taskParams));
        for (i = 0; i < isize(*cfg->taskParams); i++) {
          printf("  ");
          writeParameter(cfg->getTaskParam(i), stdout);
          printf("\n");
        }
      } else {
        logError("readEmbryos");
        printf("  error: couldn't read %d task params for embryo %d\n",
               numTaskParams, cfg->id);
        retval = 0;
      }
    }
    embryos->emplace_back(cfg);

    // we need to call computeComponentParameterSizes() for the embryos,
    // since the designer may not have set the # bits correctly.
    for (i = 0; i < cfg->numPrototypes(); i++) {
      cfg->getPrototype(i)->computeComponentParameterSizes();
    }
  }
  fclose(fp);

  if (isize(*embryos) == 0) {
    logError("readEmbryos");
    logPrintf("  couldn't read any embryos from %s\n", fname);
    retval = 0;
  }

  if (!retval) logPrintf("readEmbryos failed.\n");

  return retval;
}

int readPopulation(pmObject *obj) {
  int i, id, maxId;
  double raw, std, adj, norm, del;

  if (!popFilename) {
    logPrintf("no popFilename in .p file.\n");
    return 0;
  }
  FILE *fp = fopen(popFilename, "r");

  if (!fp) {
    logError("readPopulation");
    logPrintf("  couldn't open population file %s\n", popFilename);
    return 0;
  }

  cfgRecord *rec;
  configuration *cfg;
  int instances;
  unsigned long moduleKey, paramKey;

  maxId = 0;

  while (fscanf(fp, "%d", &id) == 1) {
    if (!obj->params.reevaluatePopulation) {
      rec = new cfgRecord(NULL, obj->params.numMetrics);
    }

    if (obj->params.readFitness) {
      if (fscanf(fp, "%d %lu %lu", &instances, &moduleKey, &paramKey) != 3) {
        logError("readPopulation");
        logPrintf("  couldn't read # instances & keys for cfg %d\n", id);
        return 0;
      }

      for (i = 0; i < obj->params.numMetrics; i++) {
        if (fscanf(fp, "%lf %lf %lf %lf %lf", &raw, &std, &adj, &norm, &del) !=
            5) {
          logError("readPopulation");
          logPrintf("  couldn't read metric %d for cfg %d\n", i, id);
          return 0;
        } else if (!obj->params.reevaluatePopulation) {
          if (adj < 1e-12) adj = 1e-12;
          rec->fitness[i].raw = raw;
          rec->fitness[i].std = std;
          rec->fitness[i].adj = adj;
        }
      }
    }
    if (!(cfg = readConfigurationFile(fp, obj->compDB.get()).release())) {
      logError("readPopulation");
      logPrintf("  couldn't read configuration %d\n", id);
      return 0;
    }
    if (obj->params.numTaskParams > 0 &&
        !(cfg->taskParams = readParameterList(fp, obj->params.numTaskParams))) {
      logError("readPopulation");
      logPrintf("  couldn't read task parameters for configuration %d\n", id);
      return 0;
    }

    cfg->id = id;
    if (id > maxId) maxId = id;

    if (obj->params.reevaluatePopulation) {
      obj->initialPopulation->push_back(cfg);
      // if (obj->initialPopulation->n >= obj->params.initPopSize) break;
    } else {
      rec->cfg = cfg;
      cfgRecord *tableRec;
      if (obj->pdb->addCfg(rec) == 1) {
        tableRec = obj->pdb->inHash(rec);
        logWarning("readPopulation");
        logPrintf("duplicate detected: %d (%d in table)\n", rec->cfg->id,
                  tableRec->cfg->id);
        delete rec;
      }
      // if (obj->pdb->cfgs->n >= obj->params.popSize) break;
    }
  }

  if (obj->params.reevaluatePopulation) {
    logPrintf("read %d cfgs from file %s\n", isize(*obj->initialPopulation),
              popFilename);
  } else {
    logPrintf("read %d cfgs from file %s\n", isize(obj->pdb->cfgs),
              popFilename);
    if (isize(obj->pdb->cfgs) > obj->params.popSize) {
      logPrintf("decimating to %d cfgs.\n", obj->params.popSize);
      obj->pdb->decimate(obj->params.popSize);
      if (obj->params.saveAfterDecimation) {
        char str[1000];
        obj->composeFilename(str, "init.l");
        obj->pdb->writePopulation(str);
      }
    }
  }
  setCfgId(maxId + 1);

  fclose(fp);

  return 1;
}

int readComponentDB(const char *fname, pmObject *obj) {
  if (fname && fname[0]) {
    strcpy(obj->evData.evalComponentDB, fname);
    obj->compDB = parseComponentFile(fname);
    if (!obj->compDB) {
      logError("readComponentDB");
      printf("parseComponentFile(\"%s\") failed.\n", fname);
      return 0;
    }
  } else {
    obj->evData.evalComponentDB[0] = 0;
    obj->compDB = NULL;
  }

  return 1;
}

int readModuleDB(const char *fname, const componentDB *compDB) {
  FILE *fp = fopen(fname, "r");

  if (fp) {
    if (!theModuleDB.readModuleFile(fp, compDB)) {
      logError("readModuleDB");
      logPrintf("  genModuleDB::readModuleFile(%s) failed.\n", fname);
      return 0;
    }
  } else {
    logError("readModuleDB");
    logPrintf("  couldn't open module database file %s\n", fname);
    return 0;
  }
  fclose(fp);

  return 1;
}

pmObject *readFiles(char *pfilename, char *overrideOutputDir,
                    d2kDynamicLibType initTypes) {
  pmObject *obj = new pmObject;
  const char *temp;
  setDefaults(&obj->params);

  //
  // parse .p file
  //
  if (!d2kParseFile(&parser, pfilename)) {
    logError("readFiles");
    logPrintf("  couldn't parse file %s\n", pfilename);
    return 0;
  }
  if (!loadDynamicLibs(&parser, initTypes)) {
    logWarning("readFiles");
    logPrintf("  Couldn't load dynamic libraries\n");
    logPrintf("  (This may be OK, but any unknown classes\n");
    logPrintf("  that may occur later are probably caused\n");
    logPrintf("  by this.)\n");
  }

  parser.pushContext("populationManager");

  if (overrideOutputDir) {
    strncpy(obj->outputDir, overrideOutputDir, 400);
  } else {
    if (parser.getString("outputDir", temp, 1)) {
      strncpy(obj->outputDir, temp, 400);
    }
  }
  logPrintf("outputDir = %s\n", obj->outputDir);

  //
  // initialize data objects
  //
  if (!readParameters(&obj->params)) return NULL;
  obj->pdb = new populationDB(obj->params.initPopSize, obj->params.numMetrics);
  parser.getInt("preventDuplicates", obj->pdb->preventDuplicates, 1);

  obj->initialPopulation = std::make_unique<std::vector<configuration *>>();

  // read componentDB - note: must be done before any cfgs or modules are read
  temp = 0;
  parser.getString("componentDBFilename", temp);
  if (!readComponentDB(temp, obj)) return NULL;

  // read moduleDB
  if (parser.getString("moduleDBFilename", temp)) {
    if (!readModuleDB(temp, obj->compDB.get())) {
      logError("readFiles");
      logPrintf("failed to read moduleDB file\n");
      return NULL;
    }
  } else {
    logWarning("readFiles");
    logPrintf("No moduleDB specified.\n");
    logPrintf("Disabling mutation operators that require it.\n");
    obj->params.replacementRate = 0;
    obj->params.insertionRate = 0;
  }

  int read = obj->params.readPopulation;
  if (!parser.getString("kernelFilename", temp)) {
    parser.getString("embryoFilename", temp);
  }

  if (!obj->params.readPopulation) {
    // need to read embryos;
    if (!readEmbryos(temp, &obj->embryos, obj->compDB.get(),
                     obj->params.numTaskParams))
      return NULL;
  } else
    obj->params.reuseEmbryos = 0;

  if (!readEvalInitData(obj)) return NULL;

  // NOTE: readMetrics re-parses the .p file
  if (!readMetrics(obj, pfilename)) return NULL;

  // NOTE: readComponents re-parses the .p file
  if (!readComponents(obj, pfilename)) return NULL;

  // NOTE: this must be done after readMetrics
  if (read) {
    if (!readPopulation(obj)) {
      logError("readFiles");
      printf("error in readPopulation().\n");
      return NULL;
    }
  }

  //
  // fill in some fields of the pmObject
  //

  obj->mutOps->emplace_back(new deletionOp(obj->params.deletionRate));
  obj->mutOps->emplace_back(new paramMutationOp(obj->params.paramMutationRate));
  obj->mutOps->emplace_back(
      new attachmentMutationOp(obj->params.attMutationRate));

  if (obj->params.replacementRate > 0) {
    obj->mutOps->emplace_back(
        new moduleReplacementOp(obj->params.replacementRate));
  }
  if (obj->params.insertionRate > 0) {
    obj->mutOps->emplace_back(new insertionOp(obj->params.insertionRate));
  }
  obj->mutOps->emplace_back(new permutationOp(obj->params.permutationRate));
  obj->xover = new crossoverOp(obj->params.xoverRate);
  obj->paramXover = new paramCrossoverOp(obj->params.paramXoverRate);
  obj->cpXover = new CPCrossoverOp(obj->params.cpXoverRate);
  obj->initializeProbabilityTable();

  return obj;
}
