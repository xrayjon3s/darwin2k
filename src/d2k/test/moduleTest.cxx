#include <systemIncs.h>
#include <synDB.h>
#include <genOps.h>

void main(int argc, char *argv[]) {
  FILE *fp = fopen(argv[1], "r");

  initializeDB();

  const componentDB *compDB = parseComponentFile(argv[2]);
  if (!compDB) exit(-1);

  if (!theModuleDB.readModuleFile(fp, compDB)) {
    printf("foo.\n");
    exit(-1);
  }
}
