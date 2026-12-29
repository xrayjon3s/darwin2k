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

  for (int i = 0; i < m->attachments->n; i++) {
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

  for (int i = 0; i < m->attachments->n; i++) {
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

class modulePair {
 public:
  int moduleID1, moduleID2;
  int connectorID1, connectorID2;
  modulePair *next;
};

moduleRedundancyFilter::moduleRedundancyFilter(void) { illegalPairs = NULL; }

int moduleRedundancyFilter::readParams(paramParser *ps) {
  int numIllegalPairs = 0;
  int j;
  char str[80];
  const char *moduleName;

  int retval = cfgFilter::readParams(ps);
  retval &= ps->GET_INT(numIllegalPairs);
  if (!retval) return 0;

  if (numIllegalPairs <= 0) {
    numIllegalPairs = 0;
    return 1;
  }

  illegalPairs = new ptrHash(2 * numIllegalPairs);

  for (int i = 0; i < numIllegalPairs; i++) {
    modulePair *p = new modulePair;
    p->next = NULL;

    //
    // read the first module name
    //
    sprintf(str, "moduleName1_%d", i);
    if (!ps->getString(str, moduleName)) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  couldn't read moduleName1 for pair %d\n", i);
      return 0;
    }
    p->moduleID1 = theSynDB.objClassID("module", moduleName);
    if (p->moduleID1 < 0) {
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
    p->moduleID2 = theSynDB.objClassID("module", moduleName);
    if (p->moduleID2 < 0) {
      logError("moduleRedundancyFilter::readParams()");
      logPrintf("  unknown module type %s\n", moduleName);
      return 0;
    }

    //
    // read the connector IDs, if any
    //
    p->connectorID1 = p->connectorID2 = -1;
    sprintf(str, "connectorID1_%d", i);
    ps->getInt(str, p->connectorID1, 1);

    sprintf(str, "connectorID2_%d", i);
    ps->getInt(str, p->connectorID2, 1);

    if (p->moduleID2 < p->moduleID1) {
      // need to swap info so that moduleID1 < moduleID2
      // to eliminate duplicate entries
      int temp = p->moduleID1;
      p->moduleID1 = p->moduleID2;
      p->moduleID2 = temp;

      temp = p->connectorID1;
      p->connectorID1 = p->connectorID2;
      p->connectorID2 = temp;
    }

    //
    // stick the modulePair into the hash
    //
    ptrHash *h = illegalPairs->getHash(p->moduleID1);
    if (!h) {
      // need to create a hash for moduleID1
      h = illegalPairs->addHash(p->moduleID1, numIllegalPairs * 2);
      if (!h) {
        logError("moduleRedundancyFilter::readParams()");
        logPrintf("  couldn't add pair to hash table.");
        return 0;
      }
    }

    ptrList *l = h->getBin(p->moduleID2);
    if (!l) l = h->addBin(p->moduleID2);

    modulePair *p2 = NULL;

    for (j = 0; j < l->n; j++) {
      // look through the list to see if there's
      // already an entry for moduleID1 and moduleID2
      p2 = (modulePair *)(l->list[j]);
      if (p2->moduleID1 == p->moduleID1 && p2->moduleID2 == p->moduleID2) {
        // found existing entry; break
        break;
      }
      p2 = NULL;
    }
    if (p2) {
      // found entry
      p->next = p2;
      l->list[j] = p;
    } else {
      // no entry for moduleID1 and moduleID2, so just add p to l
      l->addPtr(p);
    }
  }
  return retval;
}

// NOTE: assumes moduleID1 < moduleID2
int moduleRedundancyFilter::pairAcceptable(int moduleID1, int connID1,
                                           int moduleID2, int connID2) const {
  if (!illegalPairs) return 1;

  // get the hash for moduleID1; if NULL, no illegal pairs for module
  const ptrHash *h = illegalPairs->getHash(moduleID1);
  if (!h) return 1;

  ptrList *l = h->getBin(moduleID2);
  if (!l) return 1;

  // found the list; need to look for it for the linked list with
  // matching moduleIDs
  for (int i = 0; i < l->n; i++) {
    modulePair *p = (modulePair *)(l->list[i]);

    if (p->moduleID1 == moduleID1 && p->moduleID2 == moduleID2) {
      // found the head of the list for moduleID1 and moduleID2.
      // don't need to look through l any more after this
      do {
        if (p->connectorID1 == -1 &&
            (p->connectorID2 == -1 || p->connectorID2 == connID2))
          return 0;
        if (p->connectorID1 == connID1 &&
            (p->connectorID2 == -1 || p->connectorID2 == connID2))
          return 0;
        p = p->next;
      } while (p);
      return 1;
    }
  }

  // no list for module1 & module2; ok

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
int applyFilters(configuration *cfg, ptrList *filters) {
  for (int i = 0; i < filters->n; i++) {
    if (((cfgFilter *)(filters->list[i]))->acceptable(cfg) == 0) return 0;
  }
  return 1;
}
