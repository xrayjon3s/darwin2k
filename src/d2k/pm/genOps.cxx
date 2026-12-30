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
//   $Id: genOps.cxx,v 1.1 2002/01/30 18:05:14 xrayjones Exp $
//
// Change history:
//   $Log: genOps.cxx,v $
//   Revision 1.1  2002/01/30 18:05:14  xrayjones
//   Added genOps
//
//   Revision 1.9  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <synDB.h>
#include <parseCfg.h>
#include <genOps.h>
#include <log.h>
#include <bases.h>

genModuleDB theModuleDB;

#define MAX_TRIES 10

DEFINE_CLASS_ID(geneticOp);
DEFINE_CLASS_ID(paramMutationOp);
DEFINE_CLASS_ID(attachmentMutationOp);
DEFINE_CLASS_ID(moduleReplacementOp);
DEFINE_CLASS_ID(permutationOp);
DEFINE_CLASS_ID(insertionOp);
DEFINE_CLASS_ID(deletionOp);
DEFINE_CLASS_ID(crossoverOp);
DEFINE_CLASS_ID(paramCrossoverOp);
DEFINE_CLASS_ID(CPCrossoverOp);

//////////////////////////////////////////////////////////////////////
//
//  countSubgraphAttachments - counts the number of attachments in
//    the subgraph whose root is indicated by proto.  (i.e. starting
//    at cfg->getPrototype[proto].  this function is useful when
//    randomly choosing an attachment required for an operator; it allows
//    a uniform distribution of cut/splice points to be computed.
//  - if includeConst equals 1, then all attachments are counted; else,
//    only non-const attachements are inclued.
//  - if includeConstAng equals 1, then all attachments are counted; else,
//    only attachements with non-const twist angles are inclued.
//
//////////////////////////////////////////////////////////////////////
int countSubgraphAttachments(configuration *cfg, int includeConstAtt,
                             int includeConstAng) {
  module *m;
  int i, j, cnt = 0;

  for (i = 0; i < cfg->numPrototypes(); i++) {
    m = cfg->getPrototype(i);
    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      // only increment cnt if attachment is non-const or if we're counting
      // const attachments
      if ((includeConstAtt || (att->constFlag == VAR)) &&
          (includeConstAng || (att->twist.constFlag == VAR)))
        cnt++;
    }
  }

  return cnt;
}

void printAttachment(attachment *att) {
  logPrintf("m %d, c %d -> m %d, c %d\n", att->moduleRef, att->connectorID,
            att->otherModuleRef, att->otherConnectorID);
}

//////////////////////////////////////////////////////////////////////
//
// getAttachmentByNumber - traverses the module graph until the attachment
//   indicated by attPt is reached.  if includeConstAtt is 0, then only
//   variable attachments are counted; similarly, if includeConstAng is 0,
//   then only attachments with variable twist angles are counted.
//
//////////////////////////////////////////////////////////////////////
attachment *getAttachmentByNumber(configuration *cfg, int includeConstAtt,
                                  int includeConstAng, int attPt) {
  int i, j, cnt;

  cnt = 0;

  // loop over all attachments, increment cnt, and recurse w/ children
  for (i = 0; i < cfg->numPrototypes(); i++) {
    module *m = cfg->getPrototype(i);

    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      // only increment cnt if attachment is non-const or if we're counting
      //	 const attachments
      if ((includeConstAtt || att->constFlag == VAR) &&
          (includeConstAng || att->twist.constFlag == VAR)) {
        if (cnt == attPt) return att;
        cnt++;
      }
    }
  }

  return NULL;
}

//////////////////////////////////////////////////////////////////////
//
// getRandomAttachment - returns a random attachment that is a
//   child of the prototype module indicated by proto.  if
//   includeConstAtt is 0, then any attachment returned must
//   be variable; similarly, if includeConstAng is 0, then any
//   attachment returned must have a variable twist angle.
//
//////////////////////////////////////////////////////////////////////
attachment *getRandomAttachment(configuration *cfg, int includeConstAtt,
                                int includeConstAng) {
  int attPt = countSubgraphAttachments(cfg, includeConstAtt, includeConstAng);
  if (attPt <= 0) return NULL;

  int cnt = lrand48() % attPt;
  return getAttachmentByNumber(cfg, includeConstAtt, includeConstAng, cnt);
}

//////////////////////////////////////////////////////////////////////
//
// paramMutationOp::apply() - creates a new configuration from the
//   first configuration in args and randomly changes a single
//   non-const parameter value.
//
//////////////////////////////////////////////////////////////////////
void paramMutationOp::apply(std::vector<configuration *> *args,
                            std::vector<configuration *> *offspring) {
  int i, j;
  int numModifiable = 0;
  configuration *cfg = (*args)[0];
  module *m;
  param *p;

  offspring->clear();
  //
  // make sure there are modifiable parameters
  //
  for (i = 0; i < cfg->numPrototypes(); i++) {
    m = cfg->getPrototype(i);
    for (j = 0; j < m->numParams(); j++) {
      if (m->getParam(j)->constFlag == VAR) {
        numModifiable++;
      }
    }
  }
  if (cfg->taskParams) {
    for (i = 0; i < cfg->numTaskParams(); i++) {
      if (cfg->getTaskParam(i)->constFlag == VAR) numModifiable++;
    }
  }

  if (numModifiable > 0) {
    int paramNum = lrand48() % numModifiable;

    cfg = new configuration(*cfg);
    if (!cfg) {
      logError("paramMutationOp::apply");
      logPrintf("  cfg allocation failed.n");
      return;
    }

    for (i = 0; i < cfg->numPrototypes() && paramNum >= 0; i++) {
      m = cfg->getPrototype(i);
      for (j = 0; j < m->numParams(); j++) {
        p = m->getParam(j);
        if (p->constFlag == VAR) {
          if (--paramNum < 0) break;
        }
      }
    }
    if (paramNum >= 0 && cfg->numTaskParams() > 0) {
      for (i = 0; i < cfg->numTaskParams() && paramNum >= 0; i++) {
        p = cfg->getTaskParam(i);
        if (p->constFlag == VAR) {
          if (--paramNum < 0) break;
        }
      }
    }

    int modification = (lrand48() & 3) - 2;
    if (modification >= 0) modification++;

    int max = (1 << p->bits) - 1;
    if (p->ival + modification > max)
      p->ival = max;
    else if ((long)(p->ival) + modification < 0)
      p->ival = 0;
    else
      p->ival += modification;

    p->ival &= ~(~0UL << p->bits);
    p->computeVal();
    offspring->push_back(cfg);
  } else {
    // printf("no modifiable parameters.\n");
  }
}
//////////////////////////////////////////////////////////////////////
//
// attachmentMutationOp::apply() - creates a new configuration from the
//   first configuration in args and randomly changes a single
//   non-const attachment.
//
//////////////////////////////////////////////////////////////////////
void attachmentMutationOp::apply(std::vector<configuration *> *args,
                                 std::vector<configuration *> *offspring) {
  configuration *cfg = new configuration(*(*args)[0]);
  if (!cfg) {
    logError("attachmentMutationOp::apply");
    logPrintf("  cfg allocation failed.n");
    return;
  }

  // get a random attachment having a variable twist angle
  attachment *att = getRandomAttachment(cfg, 1, 0);

  offspring->clear();
  if (att) {
    param *p = &(att->twist);
    int modification = (lrand48() & 3) - 2;
    if (modification >= 0) modification++;

    int max = (1 << p->bits) - 1;
    if (p->ival + modification > max)
      p->ival = max;
    else if ((long)(p->ival) + modification < 0)
      p->ival = 0;
    else
      p->ival += modification;

    p->ival &= ~(~0UL << p->bits);
    p->computeVal();
    offspring->push_back(cfg);
  } else {
    delete cfg;
  }
}

int tabcount = 0;

void sortAttachments(module *m) {
  int i, j;

  for (i = 0; i < m->numAttachments() - 1; i++) {
    attachment *att1 = m->getAttachment(i);
    int minIndex = -1;
    int minID = att1->connectorID;

    for (j = i + 1; j < m->numAttachments(); j++) {
      if (m->getAttachment(j)->connectorID < minID) {
        minIndex = j;
        minID = m->getAttachment(j)->connectorID;
      }
    }
    if (minIndex != -1) {
      (*m->attachments)[i] = (*m->attachments)[minIndex];
      (*m->attachments)[minIndex] = att1;
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
//  moduleReplacementOp::apply
//
//////////////////////////////////////////////////////////////////////
void moduleReplacementOp::apply(std::vector<configuration *> *args,
                                std::vector<configuration *> *offspring) {
  int i, j, k, numAtt, alreadyPresent, n, cnt, numAttachments;
  module *protoModule, *deadModule;
  configuration *cfg = new configuration(*(*args)[0]);
  attachment *insertionPt, *att;
  int *connectionTable;

  if (!cfg) {
    logError("moduleReplacementOp::apply");
    logPrintf("  cfg allocation failed.n");
    return;
  }

  offspring->clear();
  if ((numAtt = countSubgraphAttachments(cfg, 0, 1)) <= 0) {
    delete cfg;
    return;
  }

  // find a suitable module to delete
  std::vector<module *> replacements;
  for (i = 0; i < MAX_TRIES; i++) {
    cnt = lrand48() % (numAtt + 1);
    replacements.clear();

    if (cnt < numAtt) {
      insertionPt = getAttachmentByNumber(cfg, 0, 1, cnt);
      deadModule = cfg->getPrototype(insertionPt->otherModuleRef);
      for (j = 0; j < deadModule->numAttachments(); j++) {
        // outgoing const attachment; can't replace this module
        att = deadModule->getAttachment(j);
        if (att->constFlag != VAR) break;
      }

      if (j < deadModule->numAttachments()) {
        // outgoing const attachment, so choose another replacement point
        continue;
      }
    } else {
      deadModule = cfg->getPrototype(0);
    }

    // count number of used connectors on the dead module
    int badModule;
    connectionTable = new int[deadModule->numConnectors()];
    tabcount++;
    bzero(connectionTable, deadModule->numConnectors() * sizeof(int));

    // loop over all prototypes, looking for attachments to/from the module
    for (j = 0; j < cfg->numPrototypes(); j++) {
      protoModule = cfg->getPrototype(j);
      badModule = 0;
      for (k = 0; k < protoModule->numAttachments(); k++) {
        att = protoModule->getAttachment(k);
        if (att->moduleRef == deadModule->ref) {
          connectionTable[att->connectorID] = 1;
        } else if (att->otherModuleRef == deadModule->ref) {
          if (att->constFlag != VAR) {
            // can't replace this module
            badModule = 1;
            break;
          }
          connectionTable[att->otherConnectorID] = 1;
        }
      }
      if (badModule) break;
    }
    if (badModule) {
      tabcount--;
      delete[] connectionTable;
      continue;
    }
    // see how many non-zero entries are in attachmentTable; this it the
    // number of used connectors
    numAttachments = 0;
    for (j = 0; j < deadModule->numConnectors(); j++) {
      if (connectionTable[j])
        numAttachments++;
      else
        connectionTable[j] = -1;
    }

    n = theModuleDB.numModules(deadModule->type());
    for (j = 0; j < n; j++) {
      protoModule = theModuleDB.getModule(deadModule->type(), j);
      if (protoModule->numConnectors() >= numAttachments) {
        replacements.push_back(protoModule);
      }
    }
    if (isize(replacements) > 0) {
      cnt = lrand48() % isize(replacements);
      protoModule = replacements[cnt];
      break;
    } else {
      delete[] connectionTable;
      tabcount--;
    }
  }

  if (i == MAX_TRIES) {
    // printf("No modules can be replaced.\n");
    delete cfg;
    return;
  }

  /*
  printf("replacing module %d (%s) with %s\n", deadModule->ref,
         deadModule->className(), protoModule->className());
         */

  // set up a correspondence between attachments on the module being
  // replaced and connectors on the new module
  // printf("connectionTable:\n");
  for (i = 0; i < deadModule->numConnectors(); i++) {
    if (connectionTable[i] == -1) {
      // this connector wasn't used, so don't set up a correspondence for it
      continue;
    }
    // pick a random connector
    cnt = lrand48() % protoModule->numConnectors();

    do {
      alreadyPresent = 0;
      for (j = 0; j < i; j++) {
        // see if cnt is already in the table
        if (connectionTable[j] == cnt) {
          // if so, change cnt and try again
          alreadyPresent = 1;
          cnt = (cnt + 1) % protoModule->numConnectors();
          break;
        }
      }
    } while (alreadyPresent);
    connectionTable[i] = cnt;
    // printf("[%d] -> %d\n", i, connectionTable[i]);
  }

  // change all the connector IDs of attachments to the old module
  for (i = 0; i < cfg->numPrototypes(); i++) {
    module *m = cfg->getPrototype(i);

    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      if (att->moduleRef == deadModule->ref) {
        att->connectorID = connectionTable[att->connectorID];
      } else if (att->otherModuleRef == deadModule->ref) {
        att->otherConnectorID = connectionTable[att->otherConnectorID];
        if (drand48() < 0.5) att->twist.randomize();
      }
    }
  }

  // create a copy of the prototype
  protoModule = (module *)(protoModule->copy());
  protoModule->cfg = cfg;
  protoModule->ref = deadModule->ref;

  // randomize new module's parameters
  for (i = 0; i < isize(*protoModule->params); i++) {
    param *p = protoModule->getParam(i);
    if (p->constFlag != VAR) continue;
    if (protoModule->classID() == deadModule->classID()) {
      *p = *(deadModule->getParam(i));
      if (p->constFlag == VAR) {
        int modification = (lrand48() & 3) - 2;
        if (modification >= 0) modification++;

        int max = (1 << p->bits) - 1;
        if (p->ival + modification > max)
          p->ival = max;
        else if ((long)(p->ival) + modification < 0)
          p->ival = 0;
        else
          p->ival += modification;

        p->ival &= ~(~0UL << p->bits);
        p->computeVal();
      }
    } else
      p->randomize();
  }

  // set the attachments for the new module
  for (i = 0; i < deadModule->numAttachments(); i++) {
    attachment *oldAtt = deadModule->getAttachment(i);
    attachment *att = new attachment(*oldAtt);
    if (drand48() < 0.5) att->twist.randomize();

    protoModule->attachments->push_back(att);
  }
  delete deadModule;
  delete[] connectionTable;
  tabcount--;
  (*cfg->prototypes)[protoModule->ref] = protoModule;
  sortAttachments(protoModule);

  offspring->push_back(cfg);
}

static attachment *findVariableInternalAttachment(configuration *cfg,
                                                  attachment *badAtt,
                                                  int numAttachments,
                                                  int numConnectors) {
  int i, j, k;
  int ref;
  module *m, *other;
  attachment *att;

  for (i = 0; i < MAX_TRIES; i++) {
    att = getRandomAttachment(cfg, 0, 1);
    if (!att) return NULL;

    if (att->moduleRef == 0) continue;

    ref = att->otherModuleRef;
    m = cfg->getPrototype(ref);

    for (j = 0; j < m->numAttachments(); j++) {
      if (m->getAttachment(j)->constFlag != VAR) break;
    }
    // found a non-VAR attachment from the module, so can't move it.
    if (j < m->numAttachments()) continue;

    if (ref < cfg->numPrototypes() && att != badAtt &&
        (numAttachments < 0 || m->numAttachments() == numAttachments) &&
        (numConnectors < 0 || m->numConnectors() == numConnectors)) {
      //
      // check to make sure there are no const refs to the module
      for (j = 0; att && j < ref; j++) {
        other = cfg->getPrototype(j);

        for (k = 0; att && k < other->numAttachments(); k++) {
          attachment *otherAtt = other->getAttachment(k);
          if (otherAtt->otherModuleRef == ref && otherAtt->constFlag != VAR) {
            att = NULL;
          }
        }
      }
      if (att) return att;
    }
  }
  return NULL;
}

int removeEmptyEntries(int tab[], int len) {
  int i;
  int j;

  j = 0;

  for (i = 0; i < len; i++) {
    if (tab[i]) {
      if (i != j) {
        tab[j] = tab[i];
        tab[i] = 0;
      }
      j++;
    }
  }
  /*
  printf("tab: ");
  for (i = 0; i < j; i++) {
    printf("%d ", tab[i]);
  }
  printf("\n");
  */

  return j;
}

//////////////////////////////////////////////////////////////////////
//
// void permutationOp::apply()
//
//////////////////////////////////////////////////////////////////////
void permutationOp::apply(std::vector<configuration *> *args,
                          std::vector<configuration *> *offspring) {
  int i, j, ref1, ref2;
  module *m1, *m2;
  configuration *cfg = (*args)[0];
  if (cfg->numPrototypes() < 2) return;
  cfg = new configuration(*cfg);

  attachment *att1 = NULL, *att2 = NULL;

  //
  // first, find 2 modules that are internal to the configuration, have
  // only variable references to them, and have the same number of
  // attachments
  //
  for (i = 0; i < 5; i++) {
    att1 = findVariableInternalAttachment(cfg, NULL, -1, -1);
    if (!att1) {
      delete cfg;
      return;
    }

    ref1 = att1->otherModuleRef;
    m1 = cfg->getPrototype(ref1);
    for (j = 0; j < m1->numAttachments(); j++) {
      if (m1->getAttachment(j)->constFlag != VAR) {
        // must have only VAR attachments; set att1 to null and break
        att1 = NULL;
        break;
      }
    }
    if (!att1) continue;

    att2 = findVariableInternalAttachment(cfg, att1, m1->numAttachments(),
                                          m1->numConnectors());
    if (!att2) continue;

    ref2 = att2->otherModuleRef;
    m2 = cfg->getPrototype(ref2);
    if (m2 == m1) {
      att1 = att2 = NULL;
      continue;
    }
    for (j = 0; j < m2->numAttachments(); j++) {
      if (m2->getAttachment(j)->constFlag != VAR) {
        // must have only VAR attachments; set att1 to null and break
        att2 = NULL;
        break;
      }
    }

    if (att1 && att2) break;
  }

  if (!att1 || !att2) {
    delete cfg;
    return;
  }

  //
  // next, fix refs of each of the modules' attachments
  //
  for (i = 0; i < m1->numAttachments(); i++) {
    att1 = m1->getAttachment(i);
    att2 = m2->getAttachment(i);

    // swap moduleRef
    att1->moduleRef = ref2;
    att2->moduleRef = ref1;

    // swap otherModuleRef
    int temp = att1->otherModuleRef;
    att1->otherModuleRef = att2->otherModuleRef;
    att2->otherModuleRef = temp;

    // swap otherConnectorID
    temp = att1->otherConnectorID;
    att1->otherConnectorID = att2->otherConnectorID;
    att2->otherConnectorID = temp;

    // swap handedness
    module::handedness whichSide = att1->whichSide;
    att1->whichSide = att2->whichSide;
    att2->whichSide = whichSide;
  }

  //
  // switch the positions of the modules in the prototype list,
  // and fix their refs
  //
  (*cfg->prototypes)[ref1] = m2;
  (*cfg->prototypes)[ref2] = m1;
  m1->ref = ref2;
  m2->ref = ref1;

  //
  // now, fix connectorIDs for references to the modules that are being
  // swapped
  //
  int *tab1 = new int[m1->numConnectors()];
  int *tab2 = new int[m2->numConnectors()];

  bzero(tab1, m1->numConnectors() * sizeof(int));
  bzero(tab2, m2->numConnectors() * sizeof(int));

  int limit = (ref1 > ref2) ? ref1 : ref2;

  //
  // figure out how many parent connectors there are for each module
  //
  for (i = 0; i <= limit; i++) {
    module *m = cfg->getPrototype(i);
    // printf("module %d, ref = %d\n", i, m->ref);

    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);
      // printf("attachment %d: ", j);
      // writeAttachment(att, stdout);
      // printf("\n");
      if (att->otherModuleRef == ref1) {
        tab1[att->otherConnectorID] = att->otherConnectorID + 1;
        // printf("tab1[%d] = %d\n", att->otherConnectorID,
        // tab1[att->otherConnectorID]);
      } else if (att->otherModuleRef == ref2) {
        tab2[att->otherConnectorID] = att->otherConnectorID + 1;
        // printf("tab2[%d] = %d\n", att->otherConnectorID,
        // tab2[att->otherConnectorID]);
      }
    }
  }

  int numParentConnectors1 = removeEmptyEntries(tab1, m1->numConnectors());
  int numParentConnectors2 = removeEmptyEntries(tab2, m2->numConnectors());

  //
  // damn, this is tedious.
  //
  for (i = 0; i <= limit; i++) {
    module *m = cfg->getPrototype(i);

    for (j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      if (att->otherModuleRef == ref1) {
        att->otherConnectorID = tab2[lrand48() % numParentConnectors2] - 1;
      } else if (att->otherModuleRef == ref2) {
        att->otherConnectorID = tab1[lrand48() % numParentConnectors1] - 1;
      }
    }
  }

  offspring->push_back(cfg);

  delete[] tab1;
  delete[] tab2;
}

//////////////////////////////////////////////////////////////////////
//
//  insertionOp::apply - inserts a link or joint module into a subgraph.
//  - the insertion point is chosen uniformly by first counting the
//    number of non-const attachments, choosing a random number <=
//    the number of non-const attachments, then traversing the graph
//    depth-first until the correct attachment is reached.
//
//////////////////////////////////////////////////////////////////////
void insertionOp::apply(std::vector<configuration *> *args,
                        std::vector<configuration *> *offspring) {
  int protoNum;
  int parentConnId, childConnId;
  int cnt, i, j;
  int oldChildRef, oldChildConnId;
  module *newModule, *protoModule;
  configuration *cfg = new configuration(*(*args)[0]);
  attachment *insertionPt = getRandomAttachment(cfg, 0, 1);
  attachment *childAtt;

  offspring->clear();
  if (theModuleDB.numLinks() <= 0 && theModuleDB.numJoints() <= 0) {
    // printf("no available module prototypes for insertionOp::apply().\n");
    delete cfg;
    return;
  }

  if (!insertionPt) {
    // printf("No insertion points.\n");
    delete cfg;
    return;
  }
  oldChildConnId = insertionPt->otherConnectorID;

  // choose a module to insert
  for (cnt = 0; cnt < MAX_TRIES; cnt++) {
    protoNum = lrand48() % (theModuleDB.numLinks() + theModuleDB.numJoints());
    if (protoNum < theModuleDB.numLinks()) {
      protoModule = theModuleDB.getLink(protoNum);
    } else {
      protoModule = theModuleDB.getJoint(protoNum - theModuleDB.numLinks());
    }

    if (protoModule->numConnectors() >= 2)
      break;
    else
      protoModule = NULL;
  }

  if (!protoModule) {
    // printf("couldn't find suitable prototype in insertionOp::apply().\n");
    delete cfg;
    return;
  }

  newModule = (module *)(protoModule->copy());
  newModule->cfg = cfg;

  // printf("inserting module: %s\n", newModule->className());

  // choose attachments on the new module
  parentConnId = lrand48() % newModule->numConnectors();
  // printf("parentConnId: %d\n", parentConnId);
  do {
    childConnId = lrand48() % newModule->numConnectors();
  } while (childConnId == parentConnId);
  // printf("childConnId: %d\n", childConnId);

  // make room in list of prototypes for new module
  oldChildRef = insertionPt->otherModuleRef;
  cfg->prototypes->push_back(NULL);
  for (i = cfg->numPrototypes() - 1; i > oldChildRef; i--) {
    (*cfg->prototypes)[i] = (*cfg->prototypes)[i - 1];
    cfg->getPrototype(i)->ref = i;
  }
  // insert new module into list of prototypes
  // printf("inserting new module at point %d\n", i);
  (*cfg->prototypes)[i] = newModule;
  newModule->ref = i;

  // fix up references to modules that got moved
  for (i = 0; i < cfg->numPrototypes(); i++) {
    module *protoModule = cfg->getPrototype(i);
    for (j = 0; j < protoModule->numAttachments(); j++) {
      attachment *att = protoModule->getAttachment(j);
      if (att->moduleRef >= oldChildRef) att->moduleRef++;
      if (att->otherModuleRef > oldChildRef)
        att->otherModuleRef++;
      else if (att->otherModuleRef == oldChildRef) {
        if (att->constFlag != VAR) {
          // keep connection to old child
          att->otherModuleRef++;
        } else {
          // connection goes to inserted module, so set the
          // otherConnectorID for the new module
          att->otherConnectorID = parentConnId;
        }
      }
    }
  }

  // create attachment to old child module
  childAtt = new attachment;
  childAtt->moduleRef = oldChildRef;
  childAtt->connectorID = childConnId;
  childAtt->otherModuleRef = oldChildRef + 1;
  childAtt->otherConnectorID = oldChildConnId;
  childAtt->constFlag = VAR;
  childAtt->whichSide = insertionPt->whichSide;
  childAtt->twist = insertionPt->twist;  // to initialize range,  # bits
  childAtt->twist.randomize();

  newModule->attachments->push_back(childAtt);

  for (i = 0; i < newModule->numParams(); i++) {
    param *p = newModule->getParam(i);
    if (p->constFlag == VAR) p->randomize();
  }

  // fix up attachments to new module
  insertionPt->otherModuleRef = oldChildRef;
  insertionPt->otherConnectorID = parentConnId;

  offspring->clear();
  offspring->push_back(cfg);
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
void deletionOp::apply(std::vector<configuration *> *args,
                       std::vector<configuration *> *offspring) {
  int cnt, i, j, numAtt, foundRef;
  int deadRef, childRef, childConnectorID;
  constEnum childConstFlag;
  module *protoModule, *deadModule;
  configuration *cfg = new configuration(*(*args)[0]);
  attachment *insertionPt;
  attachment *childAtt;

  offspring->clear();
  if ((numAtt = countSubgraphAttachments(cfg, 0, 1)) <= 0) {
    // printf("No modules to delete.\n");
    delete cfg;
    return;
  }

  // find a suitable module to delete
  for (i = 0; i < MAX_TRIES; i++) {
    cnt = lrand48() % numAtt;

    insertionPt = getAttachmentByNumber(cfg, 0, 1, cnt);
    deadModule = cfg->getPrototype(insertionPt->otherModuleRef);
    if (deadModule->numAttachments() == 1 &&
        deadModule->getAttachment(0)->constFlag == VAR)
      break;
  }

  if (i == MAX_TRIES) {
    // printf("No modules to delete.\n");
    delete cfg;
    return;
  }

  deadRef = insertionPt->otherModuleRef;
  // printf("deleting module %d (%s)\n", deadRef, deadModule->className());

  // find an attachment to a child of the module to be deleted
  i = lrand48() % deadModule->numAttachments();
  childAtt = deadModule->getAttachment(i);
  childRef = childAtt->otherModuleRef;
  childConnectorID = childAtt->otherConnectorID;
  childConstFlag = childAtt->constFlag;
  /*printf("using child attachment: m %d, c %d: ", deadRef,
         childAtt->connectorID);
  writeAttachment(childAtt, stdout);*/

  // go through the configuration and see if there are any const references
  // to the dead module.  if not, remove it from the list of prototypes
  // and fix up the references

  foundRef = 0;
  for (i = 0; i < cfg->numPrototypes(); i++) {
    module *protoModule = cfg->getPrototype(i);

    for (j = 0; j < protoModule->numAttachments(); j++) {
      attachment *att = protoModule->getAttachment(j);
      if (att->otherModuleRef == deadRef) {
        if (att->constFlag != VAR)
          foundRef = 1;
        else {
          // fix up reference now
          /*printf("fixing ref: m %d, c %d -> m %d, c %d\n",
                 att->otherModuleRef, att->otherConnectorID,
                 childRef, childConnectorID);*/

          att->otherModuleRef = childRef;
          att->otherConnectorID = childConnectorID;
          att->constFlag = childConstFlag; /* changed */
          att->twist.randomize();
        }
      }
    }
  }

  if (!foundRef) {
    // printf("No refs to dead module; deleting it...\n");
    // no const refs to dead module; delete it
    for (i = 0; i < deadRef; i++) {
      protoModule = cfg->getPrototype(i);

      // decrement all refs >= deadRef
      for (j = 0; j < protoModule->numAttachments(); j++) {
        attachment *att = protoModule->getAttachment(j);
        if (att->otherModuleRef >= deadRef) att->otherModuleRef--;
      }
    }

    for (i = deadRef; i < cfg->numPrototypes() - 1; i++) {
      // move each module after the dead one
      (*cfg->prototypes)[i] = (*cfg->prototypes)[i + 1];
      protoModule = cfg->getPrototype(i);
      protoModule->ref--;

      // decrement all refs >= deadRef
      for (j = 0; j < protoModule->numAttachments(); j++) {
        attachment *att = protoModule->getAttachment(j);
        att->moduleRef--;
        // since the cfg graph is acyclic, otherModuleRef > moduleRef
        // so we can automatically decrement it
        att->otherModuleRef--;
      }
    }
    cfg->prototypes->pop_back();
    delete deadModule;
  }

  offspring->clear();
  offspring->push_back(cfg);
}

configuration *crossoverOp::doCrossover(configuration *cfg, configuration *cfg2,
                                        attachment *crossover1,
                                        attachment *crossover2) {
  module *m;
  attachment *att;
  int i, j, k;
  configuration *cfg1 = new configuration(*cfg);

  // the following variables are needed because the variables on the RHS
  // change, but their original values are needed.
  int oldCnt = cfg1->numPrototypes();
  int crossover1OMR = crossover1->otherModuleRef;

  // first, add prototypes from cfg2 to prototypes in cfg1
  for (i = crossover2->otherModuleRef; i < cfg2->numPrototypes(); i++) {
    module *newProto = (module *)(cfg2->getPrototype(i)->copy());
    newProto->ref = cfg1->numPrototypes();
    newProto->cfg = cfg1;
    cfg1->prototypes->push_back(newProto);

    // fix references in newly added prototypes
    for (j = 0; j < newProto->numAttachments(); j++) {
      attachment *att = newProto->getAttachment(j);
      att->moduleRef = newProto->ref;
      att->otherModuleRef += oldCnt - crossover2->otherModuleRef;
    }
  }
  /*
  printf("------------------------------------------------------------\n\n");
  printf("after adding prototypes:\n");
  writeCfg(cfg1, stdout);
  fflush(stdout);
  */

  // fix references to the crossover point in cfg1
  for (i = 0; i < cfg1->numPrototypes(); i++) {
    m = cfg1->getPrototype(i);

    for (j = 0; j < m->numAttachments(); j++) {
      att = m->getAttachment(j);
      if (att->otherModuleRef == crossover1OMR && att->constFlag == VAR) {
        att->otherModuleRef = oldCnt;
        att->otherConnectorID = crossover2->otherConnectorID;
      }
    }
  }

  /*
  printf("------------------------------------------------------------\n\n");
  printf("after fixing references to new prototypes:\n");
  writeCfg(cfg1, stdout);
  fflush(stdout);
  */

  // remove unused prototypes from cfg1
  for (i = 1; i < cfg1->numPrototypes(); i++) {
    module *child = cfg1->getPrototype(i);
    int foundRef = 0;

    // search through lower-numbered modules looking for references.
    // if none are found, delete this module.
    for (j = 0; j < i; j++) {
      module *parent = cfg1->getPrototype(j);
      if (!parent) continue;

      for (k = 0; k < parent->numAttachments(); k++) {
        if (parent->getAttachment(k)->otherModuleRef == i) {
          // printf("found ref to module %d from module %d\n", i, j);
          // fflush(stdout);
          foundRef = 1;
          break;
        }
      }
      if (foundRef) break;
    }
    if (!foundRef) {
      // no references to this prototype, so delete it.
      // printf("removing prototype %d\n", child->ref);
      // fflush(stdout);
      delete child;
      (*cfg1->prototypes)[i] = NULL;
    }
  }

  /*
  printf("------------------------------------------------------------\n\n");
  printf("after nuking dead prototypes:\n");
  writeCfg(cfg1, stdout);
  fflush(stdout);
  */

  // now, pack remaining modules and fix up references
  int last = 0;
  for (i = 1; i < cfg1->numPrototypes(); i++) {
    m = cfg1->getPrototype(i);
    if (m) {
      // found a valid prototype
      if (last < i - 1) {
        // there were some dead prototypes before this one, so move this
        // one up.
        last++;
        (*cfg1->prototypes)[last] = m;
        (*cfg1->prototypes)[i] = NULL;
        m->ref = last;
        /*
        printf("moving module %d to %d\n", i, last);
        fflush(stdout);
        */

        // fix references to the module we just moved
        for (j = 0; j < last; j++) {
          module *temp = cfg1->getPrototype(j);
          for (k = 0; k < temp->numAttachments(); k++) {
            att = temp->getAttachment(k);
            if (att->otherModuleRef == i) att->otherModuleRef = m->ref;
          }
        }
        // fix up references in m's attachment list
        for (j = 0; j < m->numAttachments(); j++) {
          m->getAttachment(j)->moduleRef = m->ref;
        }
      } else
        last = i;
    }
  }
  cfg1->prototypes->resize(last + 1);

  /*
  printf("last: %d\n", last);
  printf("------------------------------------------------------------\n\n");
  printf("after packing remaining prototypes:\n");
  writeCfg(cfg1, stdout);
  fflush(stdout);
  */
  return cfg1;
}

//////////////////////////////////////////////////////////////////////
//
// crossoverOp::apply()
//
//////////////////////////////////////////////////////////////////////
void crossoverOp::apply(std::vector<configuration *> *args,
                        std::vector<configuration *> *offspring) {
  configuration *cfg1 = (*args)[0];
  configuration *cfg2 = (*args)[1];
  attachment *crossover1 = getRandomAttachment(cfg1, 0, 1);
  attachment *crossover2 = getRandomAttachment(cfg2, 0, 1);

  offspring->clear();

  if (crossover1 && crossover2) {
    configuration *o1 = doCrossover(cfg1, cfg2, crossover1, crossover2);
    configuration *o2 = doCrossover(cfg2, cfg1, crossover2, crossover1);
    doTaskParamXover(o1, o2);
    offspring->push_back(o1);
    offspring->push_back(o2);
  }
}

//////////////////////////////////////////////////////////////////////
//
// void doParameterCrossover(module *m1, module *m2)
//
//////////////////////////////////////////////////////////////////////
void doParameterCrossover(module *m1, module *m2) {
  int i;

  if (m1->numParams() != m2->numParams()) {
    logError("doParameterCrossover");
    logPrintf("  Mismatched param numbers:\n");
    logPrintf("  %s has %d params, %s had %d params.\n", m1->className(),
              m1->numParams(), m2->className(), m2->numParams());
    return;
  }

  if (m1->context != m2->context) return;

  for (i = 0; i < m1->numParams(); i++) {
    param *p1 = m1->getParam(i);
    param *p2 = m2->getParam(i);

    if (p1->constFlag != VAR || p2->constFlag != VAR) continue;

    if ((!m1->context || i >= m1->context->numLists() ||
         !m1->context->getList(i)) ||
        (!m2->context || i >= m2->context->numLists() ||
         !m2->context->getList(i))) {
      // need to fudge the # bits and range, since the parameter isn't
      // for component selection
      matchParameterRanges(p1, p2);
    }

    // now we can do uniform crossover

    int mask = lrand48();

    int temp1 = (mask & p1->ival) | (~mask & p2->ival);
    int temp2 = (~mask & p1->ival) | (mask & p2->ival);

    p1->ival = temp1;
    p2->ival = temp2;
  }
}

void doAttachmentCrossover(module *m1, module *m2) {
  int i, j;

  for (i = 0; i < isize(*m1->attachments); i++) {
    attachment *att1 = m1->getAttachment(i);
    param *p1 = &att1->twist;

    if (p1->constFlag != VAR) continue;

    for (j = 0; j < isize(*m2->attachments); j++) {
      attachment *att2 = m1->getAttachment(j);
      param *p2 = &att2->twist;

      if (p2->constFlag != VAR) continue;
      if (att1->connectorID != att2->connectorID) continue;

      if (p1->bits != p2->bits || p1->min != p2->min || p2->max != p2->max) {
        double min, max, res1, res2;
        // need to fudge the # bits and range

        if (p1->min < p2->min)
          min = p1->min;
        else
          min = p2->min;

        if (p1->max > p2->max)
          max = p1->max;
        else
          max = p2->max;

        res1 = (p1->max - p1->min) / (2 << p1->bits);
        res2 = (p1->max - p1->min) / (2 << p1->bits);

        if (res2 < res1) res1 = res2;

        // compute desired resolution
        int desiredSize = (int)((max - min) / res1);
        int size, nbits;

        // compute number of bits needed to achieve the desired resolution
        for (size = 2, nbits = 0; size < desiredSize; size <<= 1, nbits++)
          ;

        // reset range, # bits for both parameters
        p1->min = min;
        p1->max = max;
        p1->bits = nbits;
        p1->computeIval();

        p2->min = min;
        p2->max = max;
        p2->bits = nbits;
        p2->computeIval();
      }

      int mask = lrand48();

      int temp1 = (mask & p1->ival) | (~mask & p2->ival);
      int temp2 = (~mask & p1->ival) | (mask & p2->ival);

      p1->ival = temp1;
      p2->ival = temp2;
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
// void paramCrossoverOp::apply(std::vector<configuration *> *parents,
// std::vector<configuration *> *offspring)
//
//////////////////////////////////////////////////////////////////////
void paramCrossoverOp::apply(std::vector<configuration *> *parents,
                             std::vector<configuration *> *offspring) {
  configuration *cfg1 = (*parents)[0];
  configuration *cfg2 = (*parents)[1];

  int i, start1, start2;

  cfg1 = new configuration(*cfg1);
  cfg2 = new configuration(*cfg2);

  start1 = 0;
  start2 = 0;

  while (start1 < cfg1->numPrototypes() && start2 < cfg2->numPrototypes()) {
    module *m1 = cfg1->getPrototype(start1);
    module *m2;

    for (i = start2; i < cfg2->numPrototypes(); i++) {
      m2 = cfg2->getPrototype(i);  // was start2 instead of i--whoops!
      if (m1->classID() == m2->classID() && m1->context == m2->context) break;
    }
    if (i < cfg2->numPrototypes()) {
      // found a compatible pair
      doParameterCrossover(m1, m2);
      doAttachmentCrossover(m1, m2);
      start2++;
    }
    start1++;
  }

  doTaskParamXover(cfg1, cfg2);

  offspring->clear();
  offspring->push_back(cfg1);
  offspring->push_back(cfg2);
}

int growSubgraph(configuration *cfg1, configuration *cfg2, int root1, int root2,
                 int map1[], int map2[], constEnum constFlag) {
  int subgraphSize = 1;

  module *m1 = cfg1->getPrototype(root1);
  module *m2 = cfg2->getPrototype(root2);

  if (m1->classID() != m2->classID() || m1->context != m2->context) return 0;

  if (m1->numAttachments() == 0 || m2->numAttachments() == 0) return 1;

  int attIdx1 = 0;
  int attIdx2 = 0;

  attachment *att1 = m1->getAttachment(attIdx1);
  attachment *att2 = m2->getAttachment(attIdx2);

  while (attIdx1 < m1->numAttachments() && attIdx2 < m2->numAttachments()) {
    while (att1->connectorID < att2->connectorID &&
           attIdx1 < m1->numAttachments() - 1) {
      att1 = m1->getAttachment(++attIdx1);
    }
    while (att2->connectorID < att1->connectorID &&
           attIdx2 < m2->numAttachments() - 1) {
      att2 = m2->getAttachment(++attIdx2);
    }

    if (att1->connectorID == att2->connectorID &&
        att1->otherConnectorID == att2->otherConnectorID &&
        att1->twist == att2->twist) {
      module *c1 = cfg1->getPrototype(att1->otherModuleRef);
      module *c2 = cfg2->getPrototype(att2->otherModuleRef);

      if (c1->classID() == c2->classID()) {
        // printf("  module %d == %d\n", c1->ref, c2->ref);
        if (map1[c1->ref] < 0) {
          map1[c1->ref] = c2->ref;
        }
        if (map2[c2->ref] < 0) {
          map2[c2->ref] = c1->ref;
        }
        if (map1[c1->ref] == c2->ref && map2[c2->ref] == c1->ref) {
          if (constFlag != VAR) {
            if (att1->constFlag == VAR) att1->constFlag = constFlag;
            if (att2->constFlag == VAR) att2->constFlag = constFlag;
            if (att1->twist.constFlag == VAR) att1->twist.constFlag = constFlag;
            if (att2->twist.constFlag == VAR) att2->twist.constFlag = constFlag;
          }
          subgraphSize +=
              growSubgraph(cfg1, cfg2, c1->ref, c2->ref, map1, map2, constFlag);
        }
      }
    }
    attIdx2++;
    if (attIdx2 < m2->numAttachments()) {
      att2 = m2->getAttachment(attIdx2);
    }
  }

  return subgraphSize;
}

int findLargestCommonSubgraph(configuration *cfg1, configuration *cfg2,
                              int &root1, int &root2) {
  // map1 is a mappings from module refs in cfg1 to cfg2;
  // map2 is similar, but for cfg2->cfg1
  int *map1 = new int[cfg1->numPrototypes()];
  int *map2 = new int[cfg2->numPrototypes()];

  int largestSize = 1;
  int best1 = -1, best2 = -1;

  // look at all pairs of modules btw cfgs; if both modules in a pair
  // are the same type, grow a common subgraph rooted at those
  // modules.  record the roots of largest common subgraph (LCS)
  for (root1 = 0; root1 < cfg1->numPrototypes(); root1++) {
    for (root2 = 0; root2 < cfg2->numPrototypes(); root2++) {
      if (cfg1->getPrototype(root1)->classID() ==
          cfg2->getPrototype(root2)->classID()) {
        // fill both maps w/ -1 indicating that no relations are established
        memset(map1, 0xFF, isize(*cfg1->prototypes) * sizeof(int));
        memset(map2, 0xFF, isize(*cfg2->prototypes) * sizeof(int));

        // grow the subgraph, recording the size
        int size = growSubgraph(cfg1, cfg2, root1, root2, map1, map2);

        if (size > largestSize) {
          largestSize = size;
          best1 = root1;
          best2 = root2;
        }
      }
    }
  }

  delete[] map1;
  delete[] map2;

  root1 = best1;
  root2 = best2;

  return largestSize;
}

void resetAttachmentFlags(configuration *cfg, constEnum oldVal) {
  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module *m = cfg->getPrototype(i);

    for (int j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      if (att->constFlag == oldVal) att->constFlag = VAR;
      if (att->twist.constFlag == oldVal) att->twist.constFlag = VAR;
    }
  }
}

int checkAttachmentFlags(configuration *cfg) {
  int retval = 0;

  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module *m = cfg->getPrototype(i);

    for (int j = 0; j < m->numAttachments(); j++) {
      attachment *att = m->getAttachment(j);

      if (att->constFlag != CONST && att->constFlag != VAR) {
        logPrintf("FLAG: att->constFlag = %d\n", att->constFlag);
        retval = 1;
      }
      if (att->twist.constFlag != CONST && att->twist.constFlag != VAR) {
        logPrintf("FLAG: att->twist.constFlag = %d\n", att->twist.constFlag);
        retval = 1;
      }
    }
  }
  return retval;
}

void CPCrossoverOp::apply(std::vector<configuration *> *parents,
                          std::vector<configuration *> *offspring) {
  configuration *cfg1 = (*parents)[0];
  configuration *cfg2 = (*parents)[1];
  int root1, root2, size;

  if (fixSubgraphs != 0) {
    size = 1;
  }

  // first, find the largest common subgraph between cfg1 and cfg2
  size = findLargestCommonSubgraph(cfg1, cfg2, root1, root2);

  if (size < 2) {
    // no common subgraphs, just common modules, so use regular crossover op
    crossoverOp::apply(parents, offspring);
    return;
  }

  cfg1 = new configuration(*cfg1);
  cfg2 = new configuration(*cfg2);

  // allocate & set maps to -1
  int *map1 = new int[cfg1->numPrototypes()];
  int *map2 = new int[cfg2->numPrototypes()];
  memset(map1, 0xFF, isize(*cfg1->prototypes) * sizeof(int));
  memset(map2, 0xFF, isize(*cfg2->prototypes) * sizeof(int));

  // grow the subgraph in each cfg, setting constFlags of attachments
  // to SUBP if the subgraphs should be fixed, and COMMP if we just
  // want to temporarily mark attachments in the subgraph (for
  // choosing crossover points outside the subgraph later on)
  size = growSubgraph(cfg1, cfg2, root1, root2, map1, map2,
                      fixSubgraphs ? SUBP : COMMP);

  // first, do parameter crossover within the LCS
  for (int i = 0; i < cfg1->numPrototypes(); i++) {
    if (map1[i] != -1) {
      module *m1 = cfg1->getPrototype(i);
      module *m2 = cfg2->getPrototype(map1[i]);
      if (m1->classID() != m2->classID()) {
        logError("CPCrossoverOp::apply");
        logPrintf("bad types: %s vs %s\n", m1->className(), m2->className());
      }
      doParameterCrossover(m1, m2);
    }
  }

  // these crossover points will be outside the common subgraph,
  // since attachments w/in the subgrah have been set to SUBP or COMMP
  attachment *crossover1 = getRandomAttachment(cfg1, 0, 1);
  attachment *crossover2 = getRandomAttachment(cfg2, 0, 1);

  offspring->clear();

  if (crossover1 && crossover2) {
    // found crossover points outside common subgraph, so do
    // crossover.

    configuration *new1 = doCrossover(cfg1, cfg2, crossover1, crossover2);
    configuration *new2 = doCrossover(cfg2, cfg1, crossover2, crossover1);

    doTaskParamXover(new1, new2);

    offspring->push_back(new1);
    offspring->push_back(new2);

    if (!fixSubgraphs) {
      resetAttachmentFlags(new1, COMMP);
      resetAttachmentFlags(new2, COMMP);
    }

    delete cfg1;
    delete cfg2;

    delete[] map1;
    delete[] map2;
    return;
  } else {
    // look for a crossover point before the first branch of the subgraph
    int maxCrossoverDepth = 0;

    module *m1 = cfg1->getPrototype(root1);
    module *m2 = cfg2->getPrototype(root2);
    module *next1, *next2;

    // man, i hope i never have to look at this stuff again...
    for (int pass = 0; pass < 2; pass++) {
      int numSharedConnections;
      int attIdx1;
      int attIdx2;

      do {
        attIdx1 = 0;
        attIdx2 = 0;
        numSharedConnections = 0;

        while (attIdx1 < m1->numAttachments() &&
               attIdx2 < m2->numAttachments()) {
          attachment *att1 = m1->getAttachment(attIdx1);
          attachment *att2 = m2->getAttachment(attIdx2);

          while (att1->connectorID < att2->connectorID &&
                 attIdx1 < m1->numAttachments() - 1) {
            att1 = m1->getAttachment(++attIdx1);
          }
          while (att2->connectorID < att1->connectorID &&
                 attIdx2 < m2->numAttachments() - 1) {
            att2 = m2->getAttachment(++attIdx2);
          }

          if (att1->connectorID == att2->connectorID &&
              att1->otherConnectorID == att2->otherConnectorID &&
              att1->twist == att2->twist &&
              (att1->constFlag == COMMP ||
               (att1->constFlag == SUBP && fixSubgraphs)) &&
              (att2->constFlag == COMMP ||
               (att2->constFlag == SUBP && fixSubgraphs))) {
            module *c1 = cfg1->getPrototype(att1->otherModuleRef);
            module *c2 = cfg2->getPrototype(att2->otherModuleRef);

            if (map1[c1->ref] == c2->ref && map2[c2->ref] == c1->ref) {
              if (++numSharedConnections > 1) break;
              next1 = c1;
              next2 = c2;
              crossover1 = att1;
              crossover2 = att2;
            }
          }

          attIdx2++;
        }

        // finished looping over attachments; check to see if there
        // were any branches
        if (numSharedConnections == 1) {
          if (pass == 0)
            maxCrossoverDepth++;
          else if (--maxCrossoverDepth <= 0)
            break;
        }

        m1 = next1;
        m2 = next2;
      } while (numSharedConnections == 1);

      if (pass == 0) {
        if (maxCrossoverDepth > 0)
          maxCrossoverDepth = lrand48() % maxCrossoverDepth;
        else {
          crossover1 = crossover2 = NULL;
          break;
        }
      }
    } /* for */

    if (crossover1) {
      /*
      printf("found crossover point within LCS:\n");
      printf("crossover1: module = %d, otherModule = %d\n",
             crossover1->moduleRef, crossover1->otherModuleRef);
      printf("crossover2: module = %d, otherModule = %d\n",
             crossover2->moduleRef, crossover2->otherModuleRef);
             */
      configuration *new1 = doCrossover(cfg1, cfg2, crossover1, crossover2);
      configuration *new2 = doCrossover(cfg2, cfg1, crossover2, crossover1);

      offspring->push_back(new1);
      offspring->push_back(new2);
      doTaskParamXover(new1, new2);

      if (!fixSubgraphs) {
        resetAttachmentFlags(new1, COMMP);
        resetAttachmentFlags(new2, COMMP);
      }

      delete cfg1;
      delete cfg2;

      delete[] map1;
      delete[] map2;
      return;
    }
  } /* else */

  // couldn't find any crossover points outside the LCS, or find a
  // valid crossover point within the LCS, so just add cfgs that have
  // already had parameter crossover performed within the LCS

  offspring->push_back(cfg1);
  offspring->push_back(cfg2);
  doTaskParamXover(cfg1, cfg2);

  if (!fixSubgraphs) {
    resetAttachmentFlags(cfg1, COMMP);
    resetAttachmentFlags(cfg2, COMMP);
  }

  delete[] map1;
  delete[] map2;
}

genModuleDB::genModuleDB(void) {
  links = new std::vector<module *>;
  joints = new std::vector<module *>;
  tools = new std::vector<module *>;
  bases = new std::vector<module *>;
  disallowedLinks = new std::vector<module *>;
  disallowedJoints = new std::vector<module *>;
  disallowedTools = new std::vector<module *>;
  disallowedBases = new std::vector<module *>;
}

genModuleDB::~genModuleDB(void) {
  int i;

  for (i = 0; i < isize(*links); i++) {
    delete getLink(i);
  }
  delete links;

  for (i = 0; i < isize(*joints); i++) {
    delete getJoint(i);
  }
  delete joints;

  for (i = 0; i < isize(*bases); i++) {
    delete getBase(i);
  }
  delete bases;

  for (i = 0; i < isize(*tools); i++) {
    delete getTool(i);
  }
  delete tools;

  delete disallowedLinks;
  delete disallowedJoints;
  delete disallowedTools;
  delete disallowedBases;
}

void genModuleDB::addModule(module *m) {
  switch (m->type()) {
    case module::LINK:
      links->push_back(m);
      logPrintf("adding link:  ");
      break;
    case module::JOINT:
      joints->push_back(m);
      logPrintf("adding joint:  ");
      break;
    case module::TOOL:
      tools->push_back(m);
      logPrintf("adding tool:  ");
      break;
    case module::BASE:
      bases->push_back(m);
      logPrintf("adding base:  ");
      break;
  }
  logPrintf("%s  classID: %d   ", m->className(), m->classID());

  if (m->context) {
    logPrintf("context: %s [%d]\n", m->context->ctxName, m->context->index);
  } else {
    logPrintf("\n");
  }
}

void genModuleDB::setModuleStatus(module *m, int allowed) {
  std::vector<module *> *l, *d;

  switch (m->type()) {
    case module::LINK:
      l = links;
      d = disallowedLinks;
      break;
    case module::JOINT:
      l = joints;
      d = disallowedJoints;
      break;
    case module::TOOL:
      l = tools;
      d = disallowedTools;
      break;
    case module::BASE:
      l = bases;
      d = disallowedBases;
      break;
  }

  removeValue(*d, m);
  removeValue(*l, m);

  if (allowed) {
    l->push_back(m);
  } else {
    d->push_back(m);
  }
}

int genModuleDB::numModules(module::subType t) {
  switch (t) {
    case module::LINK:
      return isize(*links);
    case module::JOINT:
      return isize(*joints);
    case module::BASE:
      return isize(*bases);
    case module::TOOL:
      return isize(*tools);
  }
  return 0;
}

module *genModuleDB::getModule(module::subType t, int i) {
  switch (t) {
    case module::LINK:
      return (*links)[i];
    case module::JOINT:
      return (*joints)[i];
    case module::BASE:
      return (*bases)[i];
    case module::TOOL:
      return (*tools)[i];
  }
  return 0;
}

int genModuleDB::readModuleFile(FILE *fp, const componentDB *compDB) {
  int success = 1;

  std::vector<module *> *p = readModuleList(fp, compDB);

  if (!p) {
    logError("genModuleDB::readModuleFile");
    logPrintf("  readModuleList failed\n");
    return 0;
  }

  for (int i = 0; i < isize(*p); i++) {
    module *m = (*p)[i];
    if (m) {
      addModule(m);
      if (!m->computeComponentParameterSizes()) {
        logError("genModuleDB::readModuleFile");
        logPrintf("  %s::computeComponentParameterSizes() failed.\n",
                  m->className());
        success = 0;
      }
    } else {
      success = 0;
    }
  }

  return success;
}

void doTaskParamXover(configuration *cfg1, configuration *cfg2) {
  for (int i = 0; i < cfg1->numTaskParams(); i++) {
    param *p1 = cfg1->getTaskParam(i);
    param *p2 = cfg2->getTaskParam(i);

    if (p1->constFlag != VAR || p2->constFlag != VAR) continue;
    // need to fudge the # bits and range, since the parameter isn't
    // for component selection
    matchParameterRanges(p1, p2);

    // now we can do uniform crossover

    int mask = lrand48();

    int temp1 = (mask & p1->ival) | (~mask & p2->ival);
    int temp2 = (~mask & p1->ival) | (mask & p2->ival);

    p1->ival = temp1;
    p2->ival = temp2;
  }
}

void matchParameterRanges(param *p1, param *p2) {
  if (p1->bits != p2->bits || p1->min != p2->min || p2->max != p2->max) {
    // range, resolution are not identical
    double min, max, res1, res2;

    if (p1->min < p2->min)
      min = p1->min;
    else
      min = p2->min;

    if (p1->max > p2->max)
      max = p1->max;
    else
      max = p2->max;

    res1 = (p1->max - p1->min) / (2 << p1->bits);
    res2 = (p1->max - p1->min) / (2 << p1->bits);

    if (res2 < res1) res1 = res2;

    // compute desired resolution
    int desiredSize = (int)((max - min) / res1);
    int size, nbits;

    // compute number of bits needed to achieve the desired resolution
    for (size = 2, nbits = 0; size < desiredSize; size <<= 1, nbits++)
      ;

    // reset range, # bits for both parameters
    p1->min = min;
    p1->max = max;
    p1->bits = nbits;
    p1->computeIval();

    p2->min = min;
    p2->max = max;
    p2->bits = nbits;
    p2->computeIval();
  }
}
