#include <stdio.h>
#include <stdlib.h>
#include <synDB.h>


void main(int argc, char *argv[]) {
  initializeDB();

  const componentDB *db = parseComponentFile(argv[1]);
  if (!db) exit(-1);

  const componentContext *ctx = db->getContext(0);
  const component *motor = ctx->getComponent("rotaryActuator", 
					     "maxon2260.815");

  ptrList l2;

  printf("fixed module: %s %s\n", motor->className(), motor->name);

  ctx->copyComponentList(1, &l2);
  
  printf("full list of components: \n");
  for (int i = 0; i < l2.n; i++) {
    component *c = (component *)(l2.list[i]);
    printf("  %s %s\n", c->className(), c->name);
  }

  ctx->filterIncompatibilities(&l2, motor);

  printf("filtered components:\n");
  for (i = 0; i < l2.n; i++) {
    component *c = (component *)(l2.list[i]);
    printf("  %s %s\n", c->className(), c->name);
  }

  delete db;
}
