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
//   $Id: evcomm.cxx,v 1.23 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: evcomm.cxx,v $
//   Revision 1.23  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.22  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <cfgEvaluation.h>
#include <evcomm.h>
#include <jsonReader.h>
#include <parseCfg.h>
#include <paramParser.h>
#include <synDB.h>

#include <stdlib.h>

#include <algorithm>
#include <chrono>
#include <thread>

/// getSecs() is only for whole seconds
static double now(void) {
  std::chrono::duration<double> t =
      std::chrono::steady_clock::now().time_since_epoch();
  return t.count();
}

evaluatorClient::evaluatorClient(const std::string &name)
    : link(name), checkLoad(0) {}

evaluatorClient::~evaluatorClient(void) {}

int evaluatorClient::shouldExit(void) {
  return link.receive(EVAL_KILL_MSG_ID, NULL) || !link.isConnected(PM_NAME);
}

/// Waits while others need all processors.
void evaluatorClient::waitUntilIdle(void) {
  const double maxLoad = std::thread::hardware_concurrency() + 0.75;
  double load;
  while (getloadavg(&load, 1) == 1 && load > maxLoad) {
    logPrintf("system is busy (load %.1f); sleeping...\n", load);
    const double end = getSecs() + 60;
    while (now() < end) {
      if (shouldExit()) return;
      link.idle(1);
    }
  }
}

int evaluatorClient::init(double timeout) {
  logPrintf("Connecting to the population manager.\n");
  if (!connectToPM(&link, timeout)) return 0;
  link.send(PM_NAME, EVAL_STARTUP_MSG_ID);

  evaluatorInitData initData;
  metricSpecifierList metrics;
  // This fails early if the connection is lost.
  if (!link.receiveStruct(EVAL_INIT_MSG_ID, &initData, 300) ||
      !link.receiveStruct(METRIC_SPEC_MSG_ID, &metrics, 60)) {
    logError("evaluatorClient::init");
    logPrintf("  didn't get the initialization messages\n");
    return 0;
  }
  initData.evalParamFile[sizeof(initData.evalParamFile) - 1] = 0;
  if (metrics.numMetrics < 0 || metrics.numMetrics > evaluationResult::MAX) {
    logError("evaluatorClient::init");
    logPrintf("  bad number of metrics: %d\n", metrics.numMetrics);
    return 0;
  }

  ev = createEvaluator(initData.evalParamFile, metrics);
  if (!ev) return 0;

  theSimParser.QGET_INT(checkLoad);

  const json::Reader dbReader =
      theSimParser.root().optionalChild("componentDB");
  if (dbReader.exists()) {
    compDB = std::make_unique<componentDB>(dbReader);
    if (!theSimParser.reportErrors()) return 0;
  }
  return 1;
}

int evaluatorClient::run(void) {
  int numEvals = 0;
  double elapsed = 0;
  const double runStart = now();

  while (!shouldExit()) {
    if (checkLoad) waitUntilIdle();

    // The population manager sends more than one configuration at a time.
    std::string data;
    if (!link.receive(CFG_MSG_ID, &data)) {
      link.send(PM_NAME, EVAL_READY_MSG_ID);
      while (!link.receive(CFG_MSG_ID, &data, 0.1)) {
        if (shouldExit()) return 1;
      }
    }

    cfgMsgData msg;
    std::unique_ptr<configuration> cfg;
    if (unpackCfgMessage(data, &msg)) cfg = cfgFromText(msg.text, compDB.get());
    if (!cfg) {
      logError("evaluatorClient::run");
      logPrintf("  couldn't read a configuration\n");
      return 0;
    }
    if (cfg->numTaskParams() != ev->numTaskParams()) {
      logError("evaluatorClient::run");
      logPrintf("  configuration %d has %d task parameters instead of %d\n",
                msg.id, cfg->numTaskParams(), ev->numTaskParams());
      return 0;
    }
    cfg->id = msg.id;

    ddStatusFlag = DD_OK;
    const double start = now();
    evaluationResult result;
    if (!evaluateCfg(ev.get(), *cfg, msg.useMetric, &result) &&
        !theSimParser.ok()) {
      logError("evaluatorClient::run");
      logPrintf("  the evaluator's parameter file has errors. exiting.\n");
      return 0;
    }
    link.sendStruct(PM_NAME, EVAL_RESULT_MSG_ID, result);

    const double end = now();
    numEvals++;
    elapsed += end - start;
    logPrintf("[%d] configuration %d: %.3fs  average: %.3fs  busy: %.1f%%\n",
              numEvals, msg.id, end - start, elapsed / numEvals,
              100 * elapsed / (end - runStart));
  }
  return 1;
}
