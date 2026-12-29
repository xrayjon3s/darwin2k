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

#include <globals.h>
#include <configuration.h>
#include <sriController.h>
#include <metrics.h>
#include <evaluator.h>
#include <paramParser.h>
#include <bases.h>
#include <synDB.h>
#include <apTypes.h>
#include <antennaEvaluator.h>
#include <antennaPath.h>

antennaEvaluator::antennaEvaluator(void) {
  terrainAmplitudeL = terrainAmplitudeR = 0.3;
  terrainWavelengthL = 9.0;
  terrainWavelengthR = 18.0;
  az = NULL;
  el = NULL;
  numTargets = 0;
}

antennaEvaluator::~antennaEvaluator(void) { doCleanup(1); }

int antennaEvaluator::readParams(const char *filename) {
  paramParser p;
  char str[200];

  if (!evaluator::readParams(filename)) {
    printf("evaluator::readParams(%s) failed.\n", filename);
    return 1;
  }
  d2kParseFile(&p, filename);

  p.getDouble("terrainAmplitudeL", terrainAmplitudeL);
  p.getDouble("terrainAmplitudeR", terrainAmplitudeR);
  p.getDouble("terrainWavelengthL", terrainWavelengthL);
  p.getDouble("terrainWavelengthR", terrainWavelengthR);

  p.getInt("numTargets", numTargets);

  az = new double[numTargets];
  el = new double[numTargets];

  bzero(az, numTargets * sizeof(double));
  bzero(el, numTargets * sizeof(double));

  for (int i = 0; i < numTargets; i++) {
    sprintf(str, "az%d", i);
    p.getDouble(str, az[i]);

    sprintf(str, "el%d", i);
    p.getDouble(str, el[i]);
  }

  setupPaths();

  return 1;
}

void antennaEvaluator::setupPaths(void) {
  for (int i = 0; i < numTargets; i++) {
    path *p = new antennaPath(1);
    ptrList *l = new ptrList(1);

    l->addPtr(p);
    so->paths.addPtr(l);

    p->pl = NULL;

    p->tol = 0.005;
    p->vel = 2.0;
    p->omega = 4 * M_PI;
    p->maxAcc = 10;
    p->maxOmegaDot = 4 * M_PI;
    p->angleTol = 0.5 * (M_PI / 180.0);

    p->endPtNum = 0;
    p->waypt[0] = triple(0, 0, 0);

    // don't care about position, just pointing
    p->numTranslationsIgnored = 3;
    p->ignoreTranslation[0] = triple(1, 0, 0);
    p->ignoreTranslation[1] = triple(0, 1, 0);
    p->ignoreTranslation[2] = triple(0, 0, 1);

    // az & el are for the desired direction of the z axis, which points up
    // by default.  But az and el are based on the x axis, so we first need
    // to rotate the z axis to line up with x

    quaternion rot(cos(M_PI / 4), sin(M_PI / 4) * triple(0, 1, 0));
    quaternion elRot(cos(-el[i] / 2), sin(-el[i] / 2) * triple(0, 1, 0));
    quaternion azRot(cos(az[i] / 2), sin(az[i] / 2) * triple(0, 0, 1));

    p->orientation[0] = azRot * elRot * rot;

    // ignore rotations about axis pointing towards antenna target.
    // this direction can be computed by taking the z axis and rotating
    // it to point in the desired antenna direction.

    p->numRotationsIgnored = 1;
    p->ignoreRotation[0] =
        p->orientation[0] * triple(0, 0, 1) * ~p->orientation[0];
  }
}

int antennaEvaluator::init(ptrList *Cfgs) {
  int i;

  ctrl = new simController(Cfg);
  evaluator::init(Cfgs);

  base = (antennaChassis *)cfg->getBase();

  if (strcmp(base->className(), antennaChassis::staticClassName())) {
    printf("error in antennaEvaluator::init(): configuration's base\n");
    printf("  is of wrong type: %s (should be antennaChassis).\n",
           base->className());
    return 0;
  }

  switch (base->whichType) {
    case 0:
      printf("conventional chassis.\n");
      break;
    case 1:
      printf("nomad-type chassis.\n");
      break;
    case 2:
      printf("rocker-bogie chassis.\n");
      break;
  }

  setTerrainParameters(base->whichType, terrainAmplitudeL, terrainWavelengthL,
                       terrainAmplitudeR, terrainWavelengthR, base->wheelbase,
                       base->wheelRadius, base->wheelSep);

  ctrl->setMode(simController::NORMAL);
  cfg->setMotionMode(configuration::CHAINS_ONLY);

  for (i = 0; i < so->metrics.n; i++) {
    so->getMetric(i)->reset();
  }

  return 1;
}

void antennaEvaluator::doCleanup(int deletingThis) {
  if (ctrl) delete ctrl;
  ctrl = NULL;

  if (!deletingThis) evaluator::doCleanup(0);
}

void setVehiclePose(path *p, configuration *cfg, double roll, double pitch,
                    double yaw, double rollDot, double pitchDot, double yawDot,
                    triple &omega, double dt) {
  quaternion qroll(cos(roll / 2), sin(roll / 2) * triple(0, 1, 0));
  quaternion qpitch(cos(pitch / 2), sin(pitch / 2) * triple(1, 0, 0));
  quaternion qyaw(cos(yaw / 2), sin(yaw / 2) * triple(0, 0, 1));

  cfg->updatePose(qyaw * qpitch * qroll, triple(0, 0, 0));

#if 0
  omega = triple(qyaw*qpitch*triple(0, rollDot, 0)*(~(qyaw*qpitch)) +
		 qyaw*triple(pitchDot, 0, 0)*(~qyaw)) +
    triple(0, 0, yawDot);
  omega = p->makeRotationProjection(omega);
  triple omega2 = 
    p->makeRotationProjection(computeOmega(oldQ, cfg->mech->root->Q, 1));

  cout << "baseOmega  " << simTime << " " << abs(omega) << endl;
  cout << "baseRot " << simTime << " " << abs(omega2) << endl;
#endif
}

void antennaEvaluator::evaluateConfiguration(void) {
  double xl, xr;
  double velocity;
  double t, dt;
  double roll, pitch, yaw;
  double rollDot, pitchDot, yawDot;
  int reachedStart = 0;
  triple omega;
  int i, j, target;
  double timeLimit;

  extern void setMinSV(double);

  velocity = 0.5;

  yawDot = M_PI / 15;

  resetTimer();
  initDisplay();

  dt = so->dt;
  ctrl->minRate = 0;
  simTime = bs->current_time = 0;

  setMinSV(1e-2);

  for (target = 0; target < numTargets; target++) {
    xl = xr = 0.0;
    roll = pitch = yaw = 0.0;

    path *p = so->getPath(target, 0);
    cfg->setToolPath(0, p);
    p->reset();
    p->computeProjectionMatrix();

    //
    // so the pointing device doesn't start in a singular configuration,
    // set the initial joint angles to be a little off center
    //
    for (i = 0; i < cfg->numChains(); i++) {
      serialChain *c = cfg->getChain(i);

      for (j = 0; j < c->numJoints(); j++) {
        joint *jt = c->getJoint(j);
        jt->val = jt->min * 0.45 + jt->max * 0.55;
      }
    }

    //
    // compute initial vehicle pose
    //
    computeVehiclePose(xl, xr, roll, pitch, yaw, rollDot, pitchDot, yawDot,
                       velocity, dt);
    setVehiclePose(p, cfg, roll, pitch, yaw, rollDot, pitchDot, yawDot, omega,
                   dt);

    //
    // move antenna to initial location
    //
    timeLimit = bs->current_time + 6.0;
    do {
      ctrl->stepForward(so->dt);
      dt = ctrl->lastStepsize;
      reachedStart = 1;
      if (!p->reachedFirstPt) {
        reachedStart = 0;
      }
      if (updateDisplay()) break;
      bs->current_time += dt;
    } while (bs->current_time < timeLimit && !checkTimeout() && !reachedStart &&
             ctrl->singularCount < 30);
    cfg->computeTorques();
    applyMetrics(&so->metrics, this, 1, 0);

    if (!reachedStart) {
      printf("couldn't reach start\n");
      printf("current_time: %.1f  reachedStart: %d  singularCount: %d\n",
             bs->current_time, reachedStart, ctrl->singularCount);
      printf("checkTimeout(): %d\n", checkTimeout());
      fflush(stdout);

      for (i = 0; i < so->metrics.n; i++) {
        metric *m = so->getMetric(i);

        if (!IS_OF_TYPE(m, pathCompletionMetric, 1)) m->setToWorst();
      }
      return;
    }

    bs->current_time = 0;

    for (t = 0; t <= 30; t = t + dt) {
      computeVehiclePose(xl, xr, roll, pitch, yaw, rollDot, pitchDot, yawDot,
                         velocity, dt);
      setVehiclePose(p, cfg, roll, pitch, yaw, rollDot, pitchDot, yawDot, omega,
                     dt);

      bs->current_time += ctrl->stepForward(so->dt);
      simTime = bs->current_time;

      cfg->computeTorques();
      applyMetrics(&so->metrics, this, 0, 1);
      if (updateDisplay()) break;

      if (ctrl->singularCount >= 30) {
        // halt
        break;
      }
    }
    cfg->computeTorques();
    applyMetrics(&so->metrics, this, 1, 0);
  }

  cleanupDisplay();
}

int initializeUserEvalDB(void) {
  printf("Adding classes for antenna evaluator.\n");
  fflush(stdout);

  ADD_DB_TYPE(module, antennaChassis, NULL);
  ADD_DB_TYPE(evaluator, antennaEvaluator, NULL);

  return 1;
}
