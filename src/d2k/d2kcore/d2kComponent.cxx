//######################################################################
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
//   $Id: d2kComponent.cxx,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: d2kComponent.cxx,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.2  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.1  2002/01/26 03:01:16  xrayjones
//   added
//
//
//######################################################################

#define D2K_INTERNAL
#include <globals.h>
#include <containers.h>
#include <paramParser.h>
#include <dyno.h>
#include <synDB.h>
#include <configuration.h>
#include <d2kComponent.h>

const char *d2kComponent::getCfgName(int i) {
  static char str[100];
  sprintf(str, "cfg%d", i);

  return str;
}

int d2kComponent::readParams(paramParser *parser) {
  int i, j;
  const char *cfgLabel;
  int numConfigurations;

  if (isize(cfgLabels) > 0) {
    // nuke all existing labels
    for (i = 0; i < isize(cfgLabels); i++) {
      if (getLabelRec(i)) delete getLabelRec(i);
    }
  }
  cfgLabels.clear();

  parser->QGET_INT(verboseLevel);

  if (verboseLevel >= SO_INFO) {
    logPrintf("d2kComponent::readParams: reading cfg labels\n");
    logPrintf("  label = %s, class = %s\n", label, className());
  }

  if (maxCfgs() < 0) {
    ////////////////////////////////////////
    // can have arbitrary number of
    // cfgs; try to read numConfigurations
    // to figure out how many we're using
    ////////////////////////////////////////

    if (parser->QGET_INT(numConfigurations)) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("d2kComponent::readParams: will read %d cfg labels",
                  numConfigurations);
      }
      for (i = 0; i < numConfigurations; i++) {
        if (parser->getString(getCfgName(i), cfgLabel, 1)) {
          cfgLabels.push_back(new cfgLabelRecord(i, cfgLabel));
        } else if (parser->getString(d2kComponent::getCfgName(i), cfgLabel,
                                     1)) {
          cfgLabels.push_back(new cfgLabelRecord(i, cfgLabel));
        }
      }
    }  // else don't read any configuration labels

  } else {
    //////////////////////////////
    // we know the maximum number
    // of cfgs; try to read labels
    //////////////////////////////

    for (i = 0; i < maxCfgs(); i++) {
      if (parser->getString(getCfgName(i), cfgLabel, 1)) {
        cfgLabels.push_back(new cfgLabelRecord(i, cfgLabel));
      }
    }
  }

  if (verboseLevel >= SO_INFO) {
    for (i = 0; i < isize(cfgLabels); i++) {
      logPrintf("cfgLabel %d: argNum = %d, label = %s\n", i,
                getLabelRec(i)->argNum, getLabelRec(i)->label);
    }
  }

  return 1;
}

int d2kComponent::init(std::vector<configuration *> *Cfgs) {
  int i, j;
  cfgs.clear();

  for (i = 0; i < isize(cfgLabels); i++) {
    // clear any old configurations
    getLabelRec(i)->cfg = NULL;
  }

  if (isize(cfgLabels) > 0) {
    // configurations were explicitly associated
    for (i = 0; i < isize(cfgLabels); i++) {
      for (j = 0; j < isize(*Cfgs); j++) {
        configuration *c = (*Cfgs)[j];
        if (!strcmp(c->label, getLabelRec(i)->label)) {
          getLabelRec(i)->cfg = c;
          if (!contains(cfgs, c)) cfgs.push_back(c);
          break;
        }
      }
      if (!getLabelRec(i)->cfg) {
        logError("d2kComponent::init");
        logPrintf("  component %s, class %s\n", label, className());
        logPrintf("  unable to find configuration with label '%s'\n",
                  getLabelRec(i)->label);
        logPrintf("  for argument %d (%s)\n", getLabelRec(i)->argNum,
                  getCfgName(getLabelRec(i)->argNum));
        return 0;
      }
    }
  } else {
    // no configurations were explicitly associated.  try to do
    // minimal error checking

    cfgs = *Cfgs;
    if (isize(cfgs) < 0) {
      logError("d2kComponent::init");
      logPrintf("  component %s, class %s\n", label, className());
      logPrintf("  bad configuration list\n");
      return 0;
    } else if (isize(cfgs) < minCfgs()) {
      logError("d2kComponent::init");
      logPrintf("  component %s, class %s\n", label, className());
      logPrintf("  too few configurations specified: %d, < %d\n", isize(cfgs),
                minCfgs());
      return 0;
    } else if (maxCfgs() > 0 && isize(cfgs) > maxCfgs() &&
               forceCfgResolution()) {
      logError("d2kComponent::init");
      logPrintf("  component %s, class %s\n", label, className());
      logPrintf("  too many cfgs supplied (%d, > %d); can't figure out\n",
                isize(cfgs), maxCfgs());
      logPrintf("  associations.\n");
      return 0;
    }
  }

  if (isize(cfgs) == 1) {
    cfg = getCfg(0);
  } else
    cfg = NULL;

  return 1;
}

int d2kComponent::cleanup(void) {
  int i;

  for (i = 0; i < isize(cfgLabels); i++) {
    // clear any old configurations
    getLabelRec(i)->cfg = NULL;
  }

  cfgLabels.clear();
  cfgs.clear();

  return 1;
}

d2kComponent::~d2kComponent(void) {
  int i;

  for (i = 0; i < isize(cfgLabels); i++) {
    if (getLabelRec(i)) delete getLabelRec(i);
  }
}
