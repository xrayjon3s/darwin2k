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
//   $Id: antennaEvaluator.cxx,v 1.7 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: antennaEvaluator.cxx,v $
//   Revision 1.7  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <configuration.h>
#include <sriController.h>
#include <metrics.h>
#include <paramParser.h>
#include <synDB.h>
#include <apModules.h>
#include <antennaEvaluator.h>
#include <antennaPath.h>
#include <sineTerrain.h>

DEFINE_CLASS_ID(antennaEvaluator);

antennaEvaluator::antennaEvaluator(void) {
  terrainAmplitudeL = terrainAmplitudeR = 0.3;
  terrainWavelengthL = 9.0;
  terrainWavelengthR = 18.0;
  velocity = 0.5;
  turnRate = M_PI / 15;
  drivingTime = 30;
  pointingTimeout = 6;
  base = NULL;
}

int antennaEvaluator::readParams(const char *filename) {
  if (!pathEvaluator::readParams(filename)) {
    logError("antennaEvaluator::readParams");
    logPrintf("  pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  if (!theSimParser.pushContext("antennaEvaluator")) return 0;
  theSimParser.QGET_QUANTITY(terrainAmplitudeL, "m");
  theSimParser.QGET_QUANTITY(terrainAmplitudeR, "m");
  theSimParser.QGET_QUANTITY(terrainWavelengthL, "m");
  theSimParser.QGET_QUANTITY(terrainWavelengthR, "m");
  theSimParser.QGET_QUANTITY(velocity, "m_per_s");
  theSimParser.QGET_QUANTITY(turnRate, "rad_per_s");
  theSimParser.QGET_QUANTITY(drivingTime, "s");
  theSimParser.QGET_QUANTITY(pointingTimeout, "s");
  theSimParser.popContext();

  if (terrainWavelengthL <= 0 || terrainWavelengthR <= 0) {
    logError("antennaEvaluator::readParams");
    logPrintf("  terrainWavelengthL and terrainWavelengthR must be > 0.\n");
    return 0;
  }
  return 1;
}

int antennaEvaluator::init(std::vector<configuration *> *Cfgs) {
  if (!pathEvaluator::init(Cfgs)) return 0;

  if (!IS_OF_TYPE(cfg->getBase(), antennaChassis, 1)) {
    logError("antennaEvaluator::init");
    logPrintf("  the configuration's base must be an antennaChassis, not %s.\n",
              cfg->getBase()->className());
    return 0;
  }
  base = (antennaChassis *)cfg->getBase();

  // the evaluator moves the base
  cfg->setMotionMode(configuration::CHAINS_ONLY);
  return 1;
}

void antennaEvaluator::setVehiclePose(const terrainVehicle &vehicle,
                                      double yaw) {
  const quaternion qroll(cos(vehicle.roll / 2),
                         sin(vehicle.roll / 2) * triple(0, 1, 0));
  const quaternion qpitch(cos(vehicle.pitch / 2),
                          sin(vehicle.pitch / 2) * triple(1, 0, 0));
  const quaternion qyaw(cos(yaw / 2), sin(yaw / 2) * triple(0, 0, 1));
  cfg->updatePose(qyaw * qpitch * qroll, origin);
}

//////////////////////////////////////////////////////////////////////
//
// int antennaEvaluator::followTarget(terrainVehicle &vehicle, genericPath *p)
//
//   returns 1 if the antenna can point at the target. How well it stays there
//   is for the metrics to measure.
//
//////////////////////////////////////////////////////////////////////
int antennaEvaluator::followTarget(terrainVehicle &vehicle, genericPath *p) {
  int error = 0;
  double yaw = 0;

  setToolPath(cfg, p->endPtNum, p);
  p->reset();
  ctrl->singularCount = 0;

  // so the pointing device doesn't start in a singular configuration, set the
  // initial joint angles to be a little off center
  for (int i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);
    for (int k = 0; k < jt->dim(); k++) {
      if (jt->useLimits(k)) jt->pos(k) = jt->min(k) * 0.45 + jt->max(k) * 0.55;
    }
  }
  cfg->updateStateFromMech();
  cfg->vel = 0;
  cfg->mech->acc = 0;
  cfg->updateMechFromState();
  vehicle.reset();
  setVehiclePose(vehicle, yaw);

  // move the antenna to its initial orientation
  const double start = ds->currentTime();
  while (!p->reachedStart) {
    ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK || checkTimeout() ||
        ds->currentTime() - start > pointingTimeout ||
        ctrl->singularCount >= 30 || updateDisplay()) {
      break;
    }
  }
  if (!p->reachedStart) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("%s: couldn't point at the target\n", p->label.c_str());
      logPrintf("  time: %.1f  singularCount: %d  checkTimeout(): %d\n",
                ds->currentTime() - start, ctrl->singularCount, checkTimeout());
    }
    return 0;
  }

  // now drive
  const double startDriving = ds->currentTime();
  while (ds->currentTime() - startDriving < drivingTime) {
    const double step = ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK) return 0;
    vehicle.move(velocity * step);
    yaw = fmod(yaw + turnRate * step, 2 * M_PI);
    setVehiclePose(vehicle, yaw);

    cfg->computeTorques(gravity);
    applyMetrics(&metrics, this, 0, 1);
    if (updateDisplay()) return 0;
    if (ctrl->singularCount >= 30 || checkTimeout()) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("%s: stopped after %.1f s\n", p->label.c_str(),
                  ds->currentTime() - startDriving);
      }
      return 0;
    }
  }
  return 1;
}

int antennaEvaluator::evaluateConfiguration(void) {
  extern void setMinSV(double);
  setMinSV(1e-2);

  resetTimer();
  resetMetrics(&metrics);
  updateDisplay();

  ds->setMode(dynamicSystem::KINEMATIC);
  ctrl->setMode(sriController::NORMAL);
  ctrl->minRate = 0;
  ctrl->lastTime = -1;

  terrainVehicle vehicle((terrainVehicle::chassisType)base->whichType,
                         sineProfile(terrainAmplitudeL, terrainWavelengthL),
                         sineProfile(terrainAmplitudeR, terrainWavelengthR),
                         base->wheelbase, base->wheelSep, base->wheelRadius);

  int success = 1;
  for (int i = 0; i < numBasePoses && success; i++) {
    for (int k = 0; k < cfg->numEndPoints(); k++) setToolPath(cfg, k, NULL);
    genericPath *p = getPath(i, 0);
    if (!p) continue;
    success = followTarget(vehicle, p);
    applyMetrics(&metrics, this, 1, 0);
  }

  if (!success) {
    // it isn't comparable to a robot that can point at all targets
    for (const auto &m : metrics) {
      if (!IS_OF_TYPE(m.get(), pathCompletionMetric, 1)) m->setToWorst();
    }
  }
  return 1;
}

int initializeUserapEvalDB(void) {
  printf("Adding antenna pointing eval types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, antennaChassis, NULL);
  ADD_DB_TYPE(d2kComponent, antennaPath, NULL);
  ADD_DB_TYPE(d2kSimulator, antennaEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(apEval);
