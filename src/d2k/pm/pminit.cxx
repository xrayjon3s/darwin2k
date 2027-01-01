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
#include <ddRandom.h>

#include <dynamicLibs.h>
#include <jsonReader.h>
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
static std::string popFilename;

void setDefaults(pmParameters *params) {
  // these are things that aren't specified in all parameter files
  params->logInterval = -1;
  params->readFitness = 1;  // not all parameter files specify it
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

  // these things are specified in existing parameter files, but it'd be nice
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
    seedRandom(randomSeed);
  }  // else no seed is used

  parser.getInt("popSize", params->popSize);
  parser.getInt("initPopSize", params->initPopSize);
  parser.getInt("maxIndividuals", params->maxIndividuals);
  parser.getInt("stageLimit", params->stageLimit);
  parser.getInt("advLimit", params->advLimit, 1);

  params->numMetrics = parser.numElements("metrics", "numMetrics");
  if (params->numMetrics == 0) {
    logError("readParameters");
    logPrintf("  the parameter file has no metrics\n");
    retval = 0;
  } else if (params->numMetrics > metricSpecifierList::MAX) {
    logError("readParameters");
    logPrintf("  the parameter file has %d metrics, but at most %d work\n",
              params->numMetrics, metricSpecifierList::MAX);
    retval = 0;
  }
  if (!parser.getInt("numTaskParams", params->numTaskParams)) {
    logError("readParameters");
    logPrintf("  numTaskParams must be specified\n");
    retval = 0;
  }

  parser.getDouble("maxMutationP", params->maxMutationP, 1);
  parser.getQuantity("runTime", "h", params->runTime);
  parser.getInt("readPopulation", params->readPopulation);
  if (params->readPopulation) {
    if (!parser.GET_STRING(popFilename)) {
      logError("readParameters");
      logPrintf("  couldn't read popFilename from parameter file.\n");
      retval = 0;
    }
  }

  parser.getInt("readFitness", params->readFitness);
  parser.getInt("reevaluatePopulation", params->reevaluatePopulation);
  parser.getInt("evaluateIndividual", params->evaluateIndividual);
  parser.getInt("saveAfterDecimation", params->saveAfterDecimation);
  parser.getInt("saveAndQuitAfterCreation", params->saveAndQuitAfterCreation);
  params->creationTimeout = params->initPopSize * 10;
  parser.getQuantity("creationTimeout", "s", params->creationTimeout);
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
  parser.getQuantity("commTimeout", "s", params->commTimeout);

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

  for (int i = 0; i < parser.numElements("pmComponents"); i++) {
    const char *componentType;
    int enabled = 1;

    parser.pushElement("pmComponents", i);
    parser.QGET_INT(enabled);
    if (!enabled) {
      parser.markUsed();
    } else {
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
    parser.popContext();
  }

  if (!retval) {
    logError("readComponents");
    logPrintf("  readComponents() failed.\n");
  }
  return retval;
}

int readMetrics(pmObject *obj, const char *pmFilename) {
  int i;
  const char *funcName;
  int reqStartGroup = 0;
  int retval = 1;

  obj->metrics.numMetrics = obj->params.numMetrics;

  obj->pdb->selectionMode = populationDB::req;
  parser.getEnum("selectionMode", {"weightedSum", "cdf", "mdf", "req"},
                 obj->pdb->selectionMode);

  parser.QGET_INT(reqStartGroup);

  switch (obj->pdb->selectionMode) {
    case populationDB::weightedSum:
      logPrintf("Using weighted sum.\n");
      // the following call is necessary for FDF stuff
      dfStatement::setContext(obj->pdb.get(), obj->params.numMetrics, NULL,
                              NULL);
      break;
    case populationDB::mdf:
      funcName = NULL;
      parser.getString("mdfFilename", funcName);
      if (funcName) {
        dfStatement::setContext(obj->pdb.get(), obj->params.numMetrics, NULL,
                                NULL);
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
        dfStatement::setContext(obj->pdb.get(), obj->params.numMetrics, NULL,
                                NULL);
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

  static const std::vector<std::string> opNames = {
      ">", ">=", "<", "<=", "==", "!=", "NOP"};
  static const int ops[] = {GT, GTE, LT, LTE, EQ, NE, NOP};

  for (i = 0; i < obj->params.numMetrics; i++) {
    metricSpecifier &spec = obj->metrics.specs[i];
    parser.pushElement("metrics", i);
    retval &= spec.readParams(&parser);

    if (obj->pdb->selectionMode == populationDB::req) {
      int op = 0;
      retval &= parser.getInt("priority", spec.priority);
      retval &= parser.getEnum("op", opNames, op);
      spec.op = ops[op];
      spec.acceptanceThresh = 0.0;
      if (spec.op != NOP) {
        retval &= parser.getDouble("thresh", spec.acceptanceThresh);
      }
    }
    parser.popContext();
  }

  if (!retval) {
    logError("readMetrics");
    logPrintf("  error(s) in the metrics of %s\n", pmFilename);
    return 0;
  }

  // if using RP, need to initialize metric selector
  if (obj->pdb->selectionMode == populationDB::req) {
    obj->pdb->selector = std::make_unique<metricSelector>(&obj->metrics);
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
    std::unique_ptr<metric> m(createMetricByName(obj->metrics.specs[i].name));
    obj->pdb->metricSense[i] = m->biggerIsBetter();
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

  temp = "";
  retval &= parser.getString("evalType", temp);
  strcpy(data->evalType, temp);

  temp = "";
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
  std::vector<std::unique_ptr<configuration>> cfgs =
      readConfigurations(fname, compDB);
  if (cfgs.empty()) {
    logError("readEmbryos");
    logPrintf("  couldn't read any embryos from %s\n", fname);
    return 0;
  }

  for (auto &cfg : cfgs) {
    cfg->id = getNextCfgId();
    logPrintf("read configuration:\n");
    writeCfg(cfg.get(), stdout);
    if (cfg->numTaskParams() != numTaskParams) {
      logError("readEmbryos");
      logPrintf("  embryo %d has %d task params instead of %d\n", cfg->id,
                cfg->numTaskParams(), numTaskParams);
      return 0;
    }

    // we need to call computeComponentParameterSizes() for the embryos,
    // since the designer may not have set the # bits correctly.
    for (int i = 0; i < cfg->numPrototypes(); i++) {
      cfg->getPrototype(i)->computeComponentParameterSizes();
    }
    embryos->push_back(std::move(cfg));
  }
  return 1;
}

int readPopulation(pmObject *obj) {
  const int numMetrics = obj->params.numMetrics;
  const bool readFitness =
      obj->params.readFitness && !obj->params.reevaluatePopulation;

  if (popFilename.empty()) {
    logPrintf("no popFilename in the parameter file.\n");
    return 0;
  }

  std::vector<std::unique_ptr<cfgRecord>> records;
  std::vector<std::unique_ptr<configuration>> cfgs = readConfigurations(
      popFilename.c_str(), obj->compDB.get(),
      [&](const json::Reader &reader, int) {
        reader.optionalChild("fitness").markUsed();
        reader.optionalChild("instances").markUsed();
        auto rec = std::make_unique<cfgRecord>(nullptr, numMetrics);
        if (readFitness) {
          const json::Reader values = reader.child("fitness");
          const std::vector<json::Reader> elements = values.elements();
          if (values.exists() && isize(elements) != numMetrics) {
            values.addError("expected the fitness for " +
                            std::to_string(numMetrics) + " metrics");
          }
          for (int i = 0; i < numMetrics && i < isize(elements); i++) {
            elements[i].get("raw", &rec->fitness[i].raw);
            elements[i].get("std", &rec->fitness[i].std);
            elements[i].get("adj", &rec->fitness[i].adj);
            if (rec->fitness[i].adj < 1e-12) rec->fitness[i].adj = 1e-12;
          }
        }
        records.push_back(std::move(rec));
      });
  if (cfgs.empty()) {
    logError("readPopulation");
    logPrintf("  couldn't read population file %s\n", popFilename.c_str());
    return 0;
  }

  int maxId = 0;
  for (int i = 0; i < isize(cfgs); i++) {
    configuration *cfg = cfgs[i].get();
    if (cfg->numTaskParams() != obj->params.numTaskParams) {
      logError("readPopulation");
      logPrintf("  configuration %d has %d task params instead of %d\n",
                cfg->id, cfg->numTaskParams(), obj->params.numTaskParams);
      return 0;
    }
    if (cfg->id > maxId) maxId = cfg->id;

    if (obj->params.reevaluatePopulation) {
      obj->initialPopulation.push_back(std::move(cfgs[i]));
    } else {
      cfgRecord *rec = records[i].get();
      rec->cfg = std::move(cfgs[i]);
      const int id = rec->cfg->id;
      const cfgRecord *tableRec = obj->pdb->inHash(rec);
      if (!obj->pdb->addCfg(std::move(records[i]))) {
        logWarning("readPopulation");
        logPrintf("duplicate detected: %d (%d in table)\n", id,
                  tableRec->cfg->id);
      }
    }
  }

  if (obj->params.reevaluatePopulation) {
    logPrintf("read %d cfgs from file %s\n", isize(obj->initialPopulation),
              popFilename.c_str());
  } else {
    logPrintf("read %d cfgs from file %s\n", isize(obj->pdb->cfgs),
              popFilename.c_str());
    if (isize(obj->pdb->cfgs) > obj->params.popSize) {
      logPrintf("decimating to %d cfgs.\n", obj->params.popSize);
      obj->pdb->decimate(obj->params.popSize);
      if (obj->params.saveAfterDecimation) {
        char str[1000];
        obj->composeFilename(str, "init.cfg.hjson");
        obj->pdb->writePopulation(str);
      }
    }
  }
  setCfgId(maxId + 1);
  return 1;
}

/// Reads the component database that the parameter file includes, if any.
int readComponentDB(pmObject *obj) {
  const json::Reader reader = parser.root().optionalChild("componentDB");
  if (!reader.exists()) return 1;
  obj->compDB = std::make_unique<componentDB>(reader);
  return parser.reportErrors();
}

int readModuleDB(const char *fname, const componentDB *compDB) {
  if (!theModuleDB.readModuleFile(fname, compDB)) {
    logError("readModuleDB");
    logPrintf("  genModuleDB::readModuleFile(%s) failed.\n", fname);
    return 0;
  }
  return 1;
}

std::unique_ptr<pmObject> readFiles(char *pfilename, char *overrideOutputDir,
                                    d2kDynamicLibType initTypes) {
  auto obj = std::make_unique<pmObject>();
  const char *temp;
  setDefaults(&obj->params);

  //
  // parse parameter file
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
  obj->pdb = std::make_unique<populationDB>(obj->params.initPopSize,
                                            obj->params.numMetrics);
  parser.getInt("preventDuplicates", obj->pdb->preventDuplicates, 1);

  // read componentDB - note: must be done before any cfgs or modules are read
  if (!readComponentDB(obj.get())) return NULL;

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
  temp = "";
  if (!parser.getString("kernelFilename", temp, read)) {
    parser.getString("embryoFilename", temp, read);
  }

  if (!obj->params.readPopulation) {
    // need to read embryos;
    if (!readEmbryos(temp, &obj->embryos, obj->compDB.get(),
                     obj->params.numTaskParams))
      return NULL;
  } else
    obj->params.reuseEmbryos = 0;

  if (!readEvalInitData(obj.get())) return NULL;

  if (!readMetrics(obj.get(), pfilename)) return NULL;

  if (!readComponents(obj.get(), pfilename)) return NULL;

  // NOTE: this must be done after readMetrics
  if (read) {
    if (!readPopulation(obj.get())) {
      logError("readFiles");
      printf("error in readPopulation().\n");
      return NULL;
    }
  }

  parser.popContext();
  parser.warnUnused();
  if (!parser.ok()) {
    logError("readFiles");
    logPrintf("  there are errors in %s (see above)\n", pfilename);
    return NULL;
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
  obj->xover = std::make_unique<crossoverOp>(obj->params.xoverRate);
  obj->paramXover =
      std::make_unique<paramCrossoverOp>(obj->params.paramXoverRate);
  obj->cpXover = std::make_unique<CPCrossoverOp>(obj->params.cpXoverRate);
  obj->initializeProbabilityTable();

  return obj;
}
