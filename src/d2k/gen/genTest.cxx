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
//   $Id: genTest.cxx,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: genTest.cxx,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <genOps.h>
#include <moduleDB.h>
#include <parseCfg.h>
#include <synIvDisp.h>

extern int numModuleTypes;

char *cfgStr[] = {
  "(testBase ((var 0.1 0.8 3 4)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 4))"
	     "((const 0 (1 0 left (var 0.0 270.0 2 0)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (2 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (3 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "())",
  /*
               "((var 1 (4 0 right (var 0.0 270.0 2 0)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.0 0.75 4 1))"
                   "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.8 4 15))"
               "((var 1 (6 0 right (var 0.0 270.0 2 3)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.0 0.75 4 1))"
                   "((var 1 (7 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (8 0 right (var 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1)) ())",
	       */
  NULL
  };

char *cfgStr2[] = {
  "(testBase ((var 0.1 0.8 3 3)"
             "(var 0.1 0.8 3 3)"
	     "(var 0.1 0.8 3 3))"
	     "((var 0 (1 0 right (var 0.0 270.0 2 0)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (2 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (3 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 15))"
               "((var 1 (4 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "())",
  NULL
  };

char *cfgStr3[] = {
  "(testBase ((var 0.1 0.8 3 3)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 5))"
	     "((var 0 (1 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (2 0 right (const 0.0 270.0 2 1)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (3 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (3 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.0 0.75 4 1))"
               "((var 1 (4 0 right (const 0.0 270.0 2 1)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.0 0.75 4 5))"
                   "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 1 4 11)"
                   "(var 0.1 0.5 3 3))"
                   "())",
  NULL
  };


#define NUM_TESTS 10

IvBodySystem *test1(void) {
  IvBodySystem *bs = new IvBodySystem;
  paramMutationOp pm(0.5);
  attachmentMutationOp am(0.5);
  deletionOp dop(0.5);
  insertionOp io(0.5);
  moduleReplacementOp mro(0.5);
  ptrList *p = new ptrList;
  ptrList *res = new ptrList;
  int i;
  FILE *fp = fopen("testModules.mdb", "r");
  configuration *newCfg[10], *tempCfg;

  theModuleDB.readModuleFile(fp);

  configuration *cfg = parseConfigurationStrings(cfgStr);
  p->addPtr(cfg);

  printf("\n\ncfg: \n");
  writeCfg(cfg, stdout);
  
  cfg->init(*bs);
  cfg->mech->root->setOriginPose(quaternion(0), triple (0, 0, 0));

  newCfg[0] = cfg;
  for (i = 1; i < 10; i++) {
    p->list[0] = newCfg[i-1];
    if (drand48() < io.prob) {
      io.apply(p, res);
      p->list[0] = res->list[0];
    }
    if (drand48() < mro.prob) {
      mro.apply(p, res);
      delete p->list[0];
      p->list[0] = res->list[0];
    }
    if (drand48() < dop.prob) {
      dop.apply(p, res);
      delete p->list[0];
      p->list[0] = res->list[0];
    }
    if (drand48() < pm.prob) {
      pm.apply(p, res);
      delete p->list[0];
      p->list[0] = res->list[0];
    }
    if (drand48() < am.prob) {
      am.apply(p, res);
      delete p->list[0];
      p->list[0] = res->list[0];
    }
    newCfg[i] = (configuration *)(res->list[0]);

    printf("\n\nnewCfg[%d]\n", i);
    writeCfg(newCfg[i], stdout);
    newCfg[i]->init(*bs);
    newCfg[i]->mech->root->setOriginPose(quaternion(0), triple (0, 6*i, 0));
    newCfg[i]->mech->setPoseFromJoints();
  }

  bs->createDisplays();
  bs->addWorldAxes();
  bs->drawScene();
  return bs;
}

IvBodySystem *test2(void) {
  IvBodySystem *bs = new IvBodySystem;
  paramMutationOp pm(0.5);
  attachmentMutationOp am(0.5);
  deletionOp dop(0.5);
  insertionOp io(0.5);
  moduleReplacementOp mro(0.5);
  crossoverOp xo(0.5);
  ptrList *p = new ptrList;
  ptrList *res = new ptrList;
  int i;
  FILE *fp = fopen("testModules.mdb", "r");
  configuration *newCfg[8];

  configuration *cfg1 = parseConfigurationStrings(cfgStr2);
  configuration *cfg2 = parseConfigurationStrings(cfgStr3);
  p->addPtr(cfg1);
  p->addPtr(cfg2);

  printf("\n\ncfg1: \n");
  writeCfg(cfg1, stdout);

  printf("\n\ncfg2: \n");
  writeCfg(cfg2, stdout);
  
  cfg1->init(*bs);
  cfg1->mech->root->setOriginPose(quaternion(0), triple (0, 0, 0));

  cfg2->init(*bs);
  cfg2->mech->root->setOriginPose(quaternion(0), triple (0, 6, 0));
  cfg2->mech->setPoseFromJoints();

  printf("applying crossover.\n");
  fflush(stdout);

  for (i = 0; i < 8; i+=2) {
    xo.apply(p, res);
    if (res->n > 0) newCfg[i] = (configuration *)(res->list[0]);
    else newCfg[i] = newCfg[i+1] = NULL;
    if (res->n > 1) newCfg[i+1] = (configuration *)res->list[1];
  }
  for (i = 0; i < 8; i++) {
    if (!newCfg[i]) continue;
    newCfg[i]->init(*bs);
    newCfg[i]->mech->root->setOriginPose(quaternion(0), triple (0, 12+i*6, 0));
    newCfg[i]->mech->setPoseFromJoints();
  }
  bs->createDisplays();
  bs->addWorldAxes();
  bs->drawScene();
  return bs;
}

void main(int argc, char *argv[]) {
  int whichCase;
  IvBodySystem *bs;

  if (argc == 2) whichCase = atoi(argv[1]);
  else whichCase = 0;
  
  if (whichCase == 0) bs = test1();
  else bs = test2();

  while(1) {
    bs->handleXEvents();
  }
}
