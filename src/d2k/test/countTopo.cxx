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
//   $Id: countTopo.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: countTopo.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <time.h>
#include <stdlib.h>
#include <configuration.h>
#include <synDB.h>
#include <parseCfg.h>
#include <path.h>

class topoNode {
 public:
  unsigned long key;
  ptrList *cfgs;
  topoNode *next;

  topoNode(configuration *archetype, unsigned long Key) {
    cfgs = new ptrList(10);
    cfgs->addPtr(archetype);
    key = Key;
  }
  configuration *getCfg(int i) { return (configuration *)(cfgs->list[i]); }
  int numCfgs(void) const { return cfgs->n; }
};

ptrList *nodes;
ptrHash *cfgHash;
int idcount = 0;
ptrList cfgs;

int topoEqual(configuration *cfg1, configuration *cfg2, module *m1 = NULL,
              module *m2 = NULL) {
  if (!m1) m1 = cfg1->getPrototype(0);
  if (!m2) m2 = cfg2->getPrototype(0);
  if (m1->classID != m2->classID) return 0;
  if (m1->numAttachments() != m2->numAttachments()) return 0;

  for (int i = 0; i < m1->attachments->n; i++) {
    attachment *att1 = m1->getAttachment(i);
    attachment *att2 = m2->getAttachment(i);
    if (att1->connectorID != att2->connectorID) return 0;
    if (att1->otherConnectorID != att2->otherConnectorID) return 0;
    module *child1 = cfg1->getPrototype(att1->otherModuleRef);
    module *child2 = cfg2->getPrototype(att2->otherModuleRef);
    if (!topoEqual(cfg1, cfg2, child1, child2)) return 0;
  }

  return 1;
}

unsigned long computeKey(configuration *cfg, module *m) {
  unsigned long moduleHash = 0;

  moduleHash += m->classID;

  for (int i = 0; i < m->attachments->n; i++) {
    attachment *att = m->getAttachment(i);
    module *m = cfg->getPrototype(att->otherModuleRef);
    moduleHash += computeKey(cfg, m) * numModuleTypes();
  }

  return moduleHash;
}

void addToHash(configuration *cfg) {
  ptrList *l;
  unsigned long key;

  key = computeKey(cfg, cfg->getPrototype(0));
  if ((l = cfgHash->getBin(key))) {
    // look through nodes w/ same hash value
    for (int i = 0; i < l->n; i++) {
      topoNode *n = (topoNode *)(l->list[i]);
      if (n->key != key) continue;

      // see if cfg has equivalent topo to n
      if (topoEqual(cfg, n->getCfg(0))) {
        // yep; add it
        n->cfgs->addPtr(cfg);
        printf("added\n");
        return;
      }  // else keep looking
    }

    // none of the nodes had cfgs w/ same topo; create new node
    topoNode *newNode = new topoNode(cfg, key);
    l->addPtr(newNode);
    nodes->addPtr(newNode);
    printf("new node\n");
    fflush(stdout);
  } else {
    // no list for that key; add one
    topoNode *newNode = new topoNode(cfg, key);
    nodes->addPtr(newNode);
    cfgHash->addPtr(newNode, key);
    printf("new node\n");
    fflush(stdout);
  }
}

void makeHash(ptrList *cfgs) {
  cfgHash = new ptrHash(cfgs->n * 2);
  nodes = new ptrList(cfgs->n);
  for (int i = 0; i < cfgs->n; i++) {
    addToHash((configuration *)(cfgs->list[i]));
  }
}

void readCfgs(char *fname, ptrList *cfgs, componentDB *compDB,
              int numTaskParams) {
  FILE *fp = fopen(fname, "r");
  configuration *cfg;

  if (!fp) {
    printf("Couldn't open configuration file %s\n", fname);
    exit(-1);
  }

  while ((cfg = readConfigurationFile(fp, compDB))) {
    cfgs->addPtr(cfg);
    readParameterList(fp, numTaskParams);
    printf(".");
    fflush(stdout);
  }
  printf("read %d configurations.\n", cfgs->n);
}

int topoComp(const void *ptr1, const void *ptr2) {
  const topoNode *n1 = *(topoNode **)ptr1;
  const topoNode *n2 = *(topoNode **)ptr2;

  return (n2->numCfgs() - n1->numCfgs());
}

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

void writeCfgTopo(FILE *fp, configuration *cfg, module *m = NULL,
                  int level = 0) {
  if (!m) m = cfg->getPrototype(0);

  for (int i = 0; i < level + 1; i++) {
    fprintf(fp, "  ");
  }

  fprintf(fp, "%s\n", m->className());

  for (i = 0; i < m->attachments->n; i++) {
    attachment *att = m->getAttachment(i);
    module *child = cfg->getPrototype(att->otherModuleRef);
    writeCfgTopo(fp, cfg, child, m->attachments->n > 1 ? level + 1 : level);
  }
}

void writeStats(const char *fname) {
  FILE *fp = fopen(fname, "w");

  printf("sorting nodes\n");
  fflush(stdout);
  qsort(nodes->list, nodes->n, sizeof(void *), topoComp);

  printf("writing %s\n", fname);
  fflush(stdout);
  for (int i = 0; i < nodes->n; i++) {
    topoNode *n = (topoNode *)(nodes->list[i]);
    configuration *cfg = n->getCfg(0);
    fprintf(fp, "* %d %d :  %d %d\n", i, n->numCfgs(), cfg->numPrototypes(),
            countDOFs(cfg->getPrototype(0)));
    writeCfgTopo(fp, cfg);
  }

  fprintf(fp, "-----------------------END STATS---------------------\n");

  for (i = 0; i < nodes->n; i++) {
    topoNode *n = (topoNode *)(nodes->list[i]);
    fprintf(fp, "\n\n# NODE %d %d\n", i, n->numCfgs());
    configuration *cfg = n->getCfg(0);
    writeCfg(cfg, fp);
    printf("\n");
  }
  fclose(fp);
  printf("done\n");
}

int main(int argc, char *argv[]) {
  const char *fname;
  int numTaskParams;

  initializeDB(initializeUserPMDB);

  if (argc != 3 && argc != 4) {
    printf("usage: %s <cfg file> <componentDB> [# task params]\n", argv[0]);
    exit(-1);
  }

  if (argc == 4) {
    numTaskParams = atoi(argv[3]);
  } else
    numTaskParams = 0;

  componentDB *compDB = parseComponentFile(argv[2]);

  readCfgs(argv[1], &cfgs, compDB, numTaskParams);
  makeHash(&cfgs);
  writeStats("topo.out");

  return 1;
}
