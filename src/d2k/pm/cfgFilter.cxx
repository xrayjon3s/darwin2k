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
//   $Id: cfgFilter.cxx,v 1.6 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: cfgFilter.cxx,v $
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <synDB.h>
#include <paramParser.h>
#include <cfgFilter.h>
#include <configuration.h>
#include <parseCfg.h>
#include <log.h>

DEFINE_CLASS_ID(cfgFilter);
DEFINE_CLASS_ID(dofFilter);
DEFINE_CLASS_ID(endPointFilter);
DEFINE_CLASS_ID(moduleRedundancyFilter);

int cfgFilter::readParams(paramParser *p) {
  verboseLevel = SO_WARNINGS;
  p->QGET_INT(verboseLevel);

  return 1;
}

////////////////////////////////////////
// dofFilter stuff
////////////////////////////////////////
int countDOFs(const module *m) {
  int cnt = 0;

  for (int i = 0; i < isize(m->attachments); i++) {
    const module *child =
        m->cfg->getPrototype(m->getAttachment(i)->otherModuleRef);
    cnt += countDOFs(child);
  }

  if (m->type() == module::BASE || m->type() == module::JOINT) {
    cnt += ((const dofModule *)m)->numDOF();
  }
  return cnt;
}

int dofFilter::acceptable(configuration *cfg) const {
  int dof = countDOFs(cfg->getPrototype(0));
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("----dofFilter----\n");
    writeCfg(cfg, stdout);
    writeCfg(cfg, logFP);
    logPrintf("dofs: %d\n", dof);
  }

  return (dof >= min && dof <= max);
}

int dofFilter::readParams(paramParser *p) {
  int retval = cfgFilter::readParams(p);
  retval &= p->GET_INT(min);
  retval &= p->GET_INT(max);
  if (verboseLevel >= SO_INFO) {
    logPrintf("dofFilter: min = %d, max = %d\n", min, max);
  }

  return retval;
}

////////////////////////////////////////
// endPointFilter stuff
////////////////////////////////////////
int countEndpoints(const module *m) {
  int cnt = 0;

  for (int i = 0; i < isize(m->attachments); i++) {
    const module *child =
        m->cfg->getPrototype(m->getAttachment(i)->otherModuleRef);
    cnt += countEndpoints(child);
  }
  if (m->type() == module::TOOL) cnt++;
  return cnt;
}

int endPointFilter::readParams(paramParser *p) {
  int retval = cfgFilter::readParams(p);
  retval = p->GET_INT(min);
  retval &= p->GET_INT(max);

  return retval;
}

int endPointFilter::acceptable(configuration *cfg) const {
  int num = countEndpoints(cfg->getPrototype(0));
  return ((num >= min) && (num <= max));
}

////////////////////////////////////////
// moduleRedundancyFilter stuff
////////////////////////////////////////

int moduleRedundancyFilter::readParams(paramParser *ps) {
  int numIllegalPairs = 0;
  char str[80];
  const char *moduleName;

  int retval = cfgFilter::readParams(ps);
  retval &= ps->GET_INT(numIllegalPairs);
  if (!retval) return 0;

  if (numIllegalPairs <= 0) {
    numIllegalPairs = 0;
    return 1;
  }

  for (int i = 0; i < numIllegalPairs; i++) {
    int moduleID1, moduleID2;

    //
    // read the first module name
    //
    sprintf(str, "moduleName1_%d", i);
    if (!ps->getString(str, moduleName)) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  couldn't read moduleName1 for pair %d\n", i);
      return 0;
    }
    moduleID1 = theSynDB.objClassID("module", moduleName);
    if (moduleID1 < 0) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  unknown module type %s\n", moduleName);
      return 0;
    }

    //
    // read the secont module name
    //
    sprintf(str, "moduleName2_%d", i);
    if (!ps->getString(str, moduleName)) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  couldn't read moduleName1 for pair %d\n", i);
      return 0;
    }
    moduleID2 = theSynDB.objClassID("module", moduleName);
    if (moduleID2 < 0) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  unknown module type %s\n", moduleName);
      return 0;
    }

    //
    // read the connector IDs, if any
    //
    int connectorID1 = -1, connectorID2 = -1;
    sprintf(str, "connectorID1_%d", i);
    ps->getInt(str, connectorID1, 1);

    sprintf(str, "connectorID2_%d", i);
    ps->getInt(str, connectorID2, 1);

    if (moduleID2 < moduleID1) {
      // need to swap info so that moduleID1 < moduleID2
      // to eliminate duplicate entries
      std::swap(moduleID1, moduleID2);
      std::swap(connectorID1, connectorID2);
    }

    illegalPairs[std::make_pair(moduleID1, moduleID2)].emplace_back(
        connectorID1, connectorID2);
  }
  return retval;
}

// NOTE: assumes moduleID1 < moduleID2
int moduleRedundancyFilter::pairAcceptable(int moduleID1, int connID1,
                                           int moduleID2, int connID2) const {
  const auto pairs = illegalPairs.find(std::make_pair(moduleID1, moduleID2));
  if (pairs == illegalPairs.end()) return 1;

  // -1 stands for any connector
  for (const std::pair<int, int> &connectors : pairs->second) {
    if ((connectors.first == -1 || connectors.first == connID1) &&
        (connectors.second == -1 || connectors.second == connID2)) {
      return 0;
    }
  }

  return 1;
}

int moduleRedundancyFilter::acceptable(configuration *cfg) const {
  int i, j;

  if (verboseLevel >= SO_DEBUG) {
    printf("\n\nmoduleRedundancyFilter::acceptable():\n");
    writeCfg(cfg, stdout);
  }
  // loop over prototypes
  for (i = 0; i < cfg->numPrototypes(); i++) {
    const module *m1 = cfg->getPrototype(i);

    // loop over attachments
    for (j = 0; j < m1->numAttachments(); j++) {
      const attachment *att = m1->getAttachment(j);
      const module *m2 = cfg->getPrototype(att->otherModuleRef);

      // have to pass args to pairAcceptable in right order
      if (m1->classID() <= m2->classID()) {
        if (!pairAcceptable(m1->classID(), att->connectorID, m2->classID(),
                            att->otherConnectorID)) {
          if (verboseLevel >= SO_DEBUG) {
            printf("%s->connector %d  and %s->connector %d disallowed [1]",
                   m1->className(), att->connectorID, m2->className(),
                   att->connectorID);
          }
          return 0;
        }
      } else {
        // need to reverse order
        if (!pairAcceptable(m2->classID(), att->otherConnectorID, m1->classID(),
                            att->connectorID)) {
          if (verboseLevel >= SO_DEBUG) {
            printf("%s->connector %d  and %s->connector %d disallowed [2]",
                   m1->className(), att->connectorID, m2->className(),
                   att->connectorID);
          }
          return 0;
        }
      }
    }
  }
  return 1;
}

////////////////////////////////////////
// misc stuff
////////////////////////////////////////
int applyFilters(configuration *cfg,
                 std::vector<std::unique_ptr<pmComponent>> *filters) {
  for (int i = 0; i < isize(*filters); i++) {
    if (((cfgFilter *)(*filters)[i].get())->acceptable(cfg) == 0) return 0;
  }
  return 1;
}
