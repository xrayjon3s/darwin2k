#include <systemIncs.h>
#include <synDB.h>
#include <components.h>
#include <configuration.h>

void main(int argc, char *argv[]) {
  initializeDB(initializeUserPMDB);

  if (argc != 4) {
    printf("usage: %s <componentDB> <module classname> <context>\n",
	   argv[0]);
    exit(-1);
  }

  componentDB *compDB = parseComponentFile(argv[1]);
  if (!compDB) printf("error reading compdb\n");

  module *m = createModuleByName(argv[2]);

  if (!m) {
    printf("createModuleByName(%s) failed\n", argv[2]);
    exit(-1);
  }

  m->context = compDB->getContextByName(argv[3]);
  if (!m->context) {
    printf("no context.\n");
    exit(-1);
  }
  configuration::verboseLevel = SO_DEBUG;
  m->computeComponentParameterSizes();
}
