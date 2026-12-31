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

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <cfgEvaluation.h>
#include <parseCfg.h>

std::unique_ptr<evaluator> createEvaluator(const char *filename,
                                           const metricSpecifierList &metrics) {
  std::unique_ptr<evaluator> ev = evaluator::createEvaluatorFromFile(filename);
  if (!ev) {
    logError("createEvaluator");
    logPrintf("  createEvaluatorFromFile(%s) failed.\n", filename);
    return nullptr;
  }
  ev->metricSpec = metrics;
  ev->createMetricsFromSpecs();
  return ev;
}

void setWorstResult(int id, int numMetrics, evaluationResult *result) {
  result->id = id;
  result->numMetrics = numMetrics;
  for (int i = 0; i < numMetrics; i++) {
    result->raw[i] = 0;
    result->std[i] = 1e6;
    result->adj[i] = 1e-6;
  }
}

static void readMetrics(evaluator *ev, evaluationResult *result) {
  for (int i = 0; i < ev->metricSpec.numMetrics; i++) {
    metric *m = ev->getMetric(ev->metricSpec.specs[i].idx);
    if (!m) {
      logPrintf("Null metric %d in readMetrics\n", i);
      continue;
    }
    if (m->isStateDependent()) {
      ((stateDependentMetric *)m)->mode = ev->metricSpec.specs[i].mode;
    }
    result->raw[i] = m->getVal();
    result->std[i] = m->getStdVal();

    if (isNan(result->raw[i])) {
      // state-dependent metrics already trap this, so this
      // is just for non-state-dependent metrics
      logWarning("readMetrics");
      logPrintf("NaN detected in metric %s\n", m->className());
      result->raw[i] = m->biggerIsBetter() ? m->lowLimit : m->highLimit;
    }
    result->adj[i] = exp(-m->getStdVal());
    if (ev->verboseLevel >= SO_DEBUG) {
      logPrintf("[%d] %s: raw = %f  std = %f  adj = %f\n", i, m->className(),
                result->raw[i], result->std[i], result->adj[i]);
    }
  }
}

int evaluateCfg(evaluator *ev, const configuration &origCfg,
                const char *useMetric, evaluationResult *result) {
  const metricSpecifierList &spec = ev->metricSpec;
  setWorstResult(origCfg.id, spec.numMetrics, result);

  auto cfg = std::make_unique<configuration>(origCfg);
  cfg->id = origCfg.id;

  for (int i = 0; i < isize(ev->metrics); i++) ev->getMetric(i)->active = 0;
  for (int i = 0; i < spec.numMetrics; i++) {
    if (useMetric[i]) ev->getMetric(spec.specs[i].idx)->active = 1;
  }

  if (ev->verboseLevel >= SO_INFO) {
    logPrintf("active metrics: ");
    for (int i = 0; i < spec.numMetrics; i++) {
      if (useMetric[i]) logPrintf("%d ", i);
    }
    logPrintf("\n\n\n\nReceived cfg: \n");
    writeCfg(cfg.get(), stdout);
    fflush(stdout);
  }

  std::vector<configuration *> cfgs(1, cfg.get());
  ev->resetTimer();

  if (!ev->init(&cfgs)) {
    logError("evaluateCfg");
    logPrintf("  %s::init() failed\n", ev->className());
    cfg.reset();
    ev->cfg = NULL;
    ev->dynoCleanup();
    return 0;
  }

  if (!ev->evaluateConfiguration()) {
    logPrintf("Failed to evaluate configuration %d\n", origCfg.id);
  }
  readMetrics(ev, result);

  ev->cleanup();
  cfg.reset();
  ev->cfg = NULL;

  if (!ev->dynoCleanup()) {
    logError("evaluateCfg");
    logPrintf("%s::dynoCleanup() failed\n", ev->className());
    setWorstResult(origCfg.id, spec.numMetrics, result);
    return 0;
  }
  return 1;
}
