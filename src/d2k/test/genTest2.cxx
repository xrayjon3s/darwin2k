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
//////////////////////////////////////////////////////////////////////

#include <systemIncs.h>
#include <genOps.h>
#include <synDB.h>
#include <parseCfg.h>

void readCfgs(char *fname, ptrList *cfgs, componentDB *compDB) {
  FILE *fp = fopen(fname, "r");
  configuration *cfg;
  
  if (!fp) {
    printf("Couldn't open configuration file %s\n", fname);
    exit(-1);
  }
  
  while ((cfg = readConfigurationFile(fp, compDB))) {
    printf("read configuration:\n");
    writeCfg(cfg, stdout);
    cfgs->addPtr(cfg);
  }
  fclose(fp);
}

void doMutation(ptrList *parents, geneticOp *op) {
  int i;
  ptrList offspring;

  printf("\n\n---------------------------------------------------\n");
  printf("%s\n", op->className());

  for (i = 0; i < 10; i++) {
    offspring.clear();
    op->apply(parents, &offspring);

    if (offspring.n > 0) {
      configuration *cfg2 = (configuration *)(offspring.list[0]);
      writeCfg(cfg2, stdout);
      printf("\n");
    }
  }
}

void doXover(ptrList *parents, geneticOp *op) {
  int i;
  ptrList offspring;

  printf("\n\n---------------------------------------------------\n");
  printf("%s\n", op->className());

  for (i = 0; i < 10; i++) {
    offspring.clear();
    op->apply(parents, &offspring);

    printf("\n-------\n");
    for (int j = 0; j < offspring.n; j++) {
      configuration *cfg2 = (configuration *)(offspring.list[j]);
      writeCfg(cfg2, stdout);
    }
  }
}

void main(int argc, char *argv[]) {
  int i, j;
  const char *componentFile = "componentDB";
  ptrList cfgs;
  componentDB *compDB;

  initializeDB();

  if (argc != 2 && argc != 3) { 
    printf("usage: %s <cfg file> (<componentDB file>)\n", argv[0]);
    exit(-1);
  }

  if (argc == 3) componentFile = argv[2];

  compDB = parseComponentFile(componentFile);
  if (!theModuleDB.readModuleFile(fopen("mdb.l", "r"), compDB)) {
    printf("couldn't read module db mdb.l\n");
    exit(-1);
  }
  readCfgs(argv[1], &cfgs, compDB);

  ptrList mutOps, xOps;

  //  mutOps.addPtr(new permutationOp(1.0));
  //mutOps.addPtr(new attachmentMutationOp(1.0));
  //mutOps.addPtr(new paramMutationOp(1.0));
  mutOps.addPtr(new moduleReplacementOp(1.0));
  mutOps.addPtr(new insertionOp(1.0));
  mutOps.addPtr(new deletionOp(1.0));

  xOps.addPtr(new crossoverOp(1.0));
  xOps.addPtr(new paramCrossoverOp(1.0));
  xOps.addPtr(new CPCrossoverOp(1.0));
  
  ptrList parents;

  for (i = 0; i < cfgs.n; i++) {
    printf("\n\n*****************************************************\n");
    writeCfg((configuration *)(cfgs.list[i]), stdout); 

    for (j = 0; j < mutOps.n; j++) {
      parents.clear();
      parents.addPtr(cfgs.list[i]);
      doMutation(&parents, (geneticOp *)(mutOps.list[j]));
    }
  }
}




