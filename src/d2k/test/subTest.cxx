#include <time.h>
#include <stdlib.h>
#include <configuration.h>
#include <parseCfg.h>
#include <genOps.h>
#include <moduleDB.h>



void main(int argc, char *argv[]) {
  if (argc != 3) {
    printf("usage: %s <cfg-file1> <cfg-file2>\n", argv[0]);
    exit(-1);
  }

  theModuleDB.addAllModules();

  configuration *cfg1 = readConfigurationFile(fopen(argv[1], "r"));
  configuration *cfg2 = readConfigurationFile(fopen(argv[2], "r"));
  int root1, root2;

  clock_t start = clock();

  ptrList parents, offspring;
  parents.addPtr(cfg1);
  parents.addPtr(cfg2);

  CPCrossoverOp cpOp(1);
  cpOp.apply(&parents, &offspring);

  for (int i = 0; i < offspring.n; i++) {
    printf("\n\n\n--------------------------------------------------\n");
    writeCfg((configuration *)(offspring.list[i]), stdout);
  }

  clock_t end = clock();
  /*
  double elapsed = (end-start)/(double)CLOCKS_PER_SEC;
  
  printf("elapsed: %g  ms/call: %g  calls/sec: %g\n",
	 elapsed, elapsed/10, 10000/elapsed);

  printf("root1 = %d  root2 = %d  size = %d\n", root1, root2, size);
  */
}
