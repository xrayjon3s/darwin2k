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
//   $Id: controller.cxx,v 1.17 2002/01/27 06:38:34 xrayjones Exp $
//
// Change history:
//   $Log: controller.cxx,v $
//   Revision 1.17  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.16  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop

DEFINE_CLASS_ID(controller);

static int ctrlTimerCB(void *userData, dynoTimer *tm, double t,
                       dynoTimer::timerAction &action) {
  controller *ctrl = (controller *)userData;
  int retval;
  int computedAcc = 0;

  if (!userData) {
    logError("ctrlTimerCB");
    logPrintf("  no controller supplied through userData argument\n");
    return 0;
  }
  if (!ctrl->active) return 1;

  ctrl->cfg->updateStateFromMech();

  if (ctrl->cfg->mech->ds->useDynamics()) {
    retval = ctrl->computeTorqueCommand(t, computedAcc);
    ctrl->inf->Tcmd = &ctrl->Tcmd;
  } else {
    retval = ctrl->computeAccelerationCommand(t);
    ctrl->inf->Tcmd = &ctrl->accCmd;
  }
  if (retval) {
    double tempDt = ctrl->maxDt();
    if (tempDt > 0) {
      ctrl->timer->dt = tempDt;
    } else {
      logWarning("ctrlTimerCB");
      logPrintf("  ignoring bad maxDt from %s: %g  (should be > 0)\n",
                ctrl->className(), tempDt);
    }
  } else {
    logError("ctrlTimerCB");
    logPrintf("  %s failed to compute command\n", ctrl->className());
  }

  return retval;
}

controller::controller(void) {
  cfg = NULL;
  inf = NULL;
  alwaysUpdate = 0;

  _maxDt = 0.03;
}

controller::~controller(void) {
  cfg = NULL;
  inf = NULL;
}

int controller::init(std::vector<configuration *> *Cfgs) {
  if (!d2kComponent::init(Cfgs)) {
    return 0;
  }
  mech = cfg->mech;

  accCmd.resize(mech->acc.size());
  Tcmd.resize(mech->T.size());

  accCmd = 0;
  Tcmd = 0;

  const bool kinematic = mech->ds->getMode() == dynamicSystem::KINEMATIC;
  auto influence =
      std::make_unique<dofInfluence>(mech, kinematic ? &accCmd : &Tcmd);
  influence->verboseLevel = verboseLevel;
  inf = mech->ds->addObject(std::move(influence));
  if (!inf) {
    logError("controller::init");
    logPrintf("  couldn't add influence to system\n");
    return 0;
  }

  timer = mech->ds->addObject(
      std::make_unique<dynoTimer>(ctrlTimerCB, maxDt(), this));
  if (!timer) {
    logError("controller::init");
    logPrintf("  dynamicSystem::addObject() failed for timer.\n");
    return 0;
  }
  timer->alwaysUpdate = alwaysUpdate;
#if 0
  if (ddStatusFlag == SO_ERRORS) {
    logError("controller::init");
    logPrintf("  detected error after creating dynoTimer.\n");
    return 0;
  }
#endif

  return 1;
}

int controller::cleanup(void) {
  if (inf) mech->ds->deleteObject(inf);
  if (timer) mech->ds->deleteObject(timer);
  inf = NULL;
  timer = NULL;
  return d2kComponent::cleanup();
}

int controller::readParams(paramParser *parser) {
  if (!d2kComponent::readParams(parser)) return 0;
  parser->QGET_INT(alwaysUpdate);
  parser->QGET_INT(verboseLevel);
  parser->getQuantity("maxDt", "s", _maxDt, 1);

  return 1;
}

int controller::reset(void) {
  Tcmd = 0;
  accCmd = 0;
  if (timer) timer->reschedule();
  return 1;
}
