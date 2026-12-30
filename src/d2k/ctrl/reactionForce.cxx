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
//   $Id: reactionForce.cxx,v 1.7 2002/01/29 06:16:32 xrayjones Exp $
//
// Change history:
//   $Log: reactionForce.cxx,v $
//   Revision 1.7  2002/01/29 06:16:32  xrayjones
//   Reorganizing
//
//   Revision 1.6  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <reactionForce.h>

DEFINE_CLASS_ID(reactionForceCalculator);

int reactionForceCalculator::readParams(paramParser *parser) {
  int retval = 1;

  parser->QGET_INT(verboseLevel);
  retval &= parser->GET_INT(endPtNum1);
  retval &= parser->GET_INT(endPtNum2);

  if (!parser->GET_STRING(pathLabel)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("reactionForceCalculator::readParams");
      logPrintf("  reactionForceCalculator %s does not have a path.\n",
                label.c_str());
    }
    retval = 0;
  }

  return retval;
}

int reactionForceCalculator::simInit(d2kSimulator *ev) {
  if (!pathLabel.empty()) {
    p = (genericPath *)sim->getComponentByLabel(pathLabel.c_str());
    if (!p) {
      if (verboseLevel >= SO_ERRORS) {
        logError("reactionForceCalculator::simInit");
        logPrintf("  can't find path %s\n", pathLabel.c_str());
        logPrintf("  (reactionForceCalculator name = %s\n", label.c_str());
        return 0;
      }
    }
  }

  return 1;
}

int reactionForceCalculator::init(std::vector<configuration *> *Cfgs) {
  int retval = d2kComponent::init(Cfgs);
  if (endPtNum1 >= 0 && endPtNum1 < cfg->numEndPoints()) {
    apply = cfg->getEndPoint(endPtNum1);
  } else {
    if (verboseLevel > SO_NONE) {
      logError("reactionForceCalculator::init");
      logPrintf("  bad endPtNum1 %d (should be between 0 and %d)\n", endPtNum1,
                cfg->numEndPoints() - 1);
    }
    retval = 0;
  }
  if (endPtNum2 >= 0 && endPtNum2 < cfg->numEndPoints()) {
    react = cfg->getEndPoint(endPtNum2);
  } else {
    if (verboseLevel > SO_NONE) {
      logError("reactionForceCalculator::init");
      logPrintf("  bad endPtNum2 %d (should be between 0 and %d)\n", endPtNum2,
                cfg->numEndPoints() - 1);
    }
    retval = 0;
  }

  return retval;
}

int reactionForceCalculator::update(int &violated) {
  violated = 0;

  if (!p || p->active && apply->userData == p) {
    react->tipForce = -apply->tipForce;
    react->tipTorque =
        -apply->tipTorque - ((apply->xworld - react->xworld) ^ apply->tipForce);
  }

  return 1;
}
