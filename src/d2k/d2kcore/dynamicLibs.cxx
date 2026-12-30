#define D2K_INTERNAL
#include <systemIncs.h>
#include <dlfcn.h>
#include <paramParser.h>
#include <dynamicLibs.h>

int loadDynamicLib(const char *lib, const char *funcName) {
  char fullpath[1024];
  void *handle;
  int (*init)(void);
  char *error;

  if (lib) {
    if (lib[0] == '/') {
      // lib is an absolute path name
      snprintf(fullpath, sizeof(fullpath), "%s", lib);
    } else {
      const char *dir = getenv("D2K_MODULE_DIR");
      if (!dir) dir = D2KMODULEDIR;
      snprintf(fullpath, sizeof(fullpath), "%s/%s", dir, lib);
    }
    printf("loading %s (%s)\n", lib, fullpath);
    handle = dlopen(fullpath, RTLD_NOW | RTLD_GLOBAL);
  } else {
    handle = dlopen(NULL, RTLD_NOW | RTLD_GLOBAL);
  }

  if (!handle) {
    logError("loadDynamicLib");
    logPrintf("  dlopen failed for library %s:\n", lib ? lib : "<no-lib>");
    logPrintf("  %s\n", dlerror());
    logPrintf("\n*********************************************\n");
    logPrintf("Make sure you have set D2K_MODULE_DIR or\n");
    logPrintf("LD_LIBRARY_PATH correctly!  See README.md\n");
    logPrintf("for details\n");
    logPrintf("*********************************************\n\n");

    return 0;
  }
  init = (int (*)(void))dlsym(handle, funcName);

  if ((error = dlerror()) != NULL) {
    logError("loadDynamicLib");
    logPrintf("  %s\n", error);
    return 0;
  }

  if (!(*init)()) {
    logError("loadDynamicLib");
    logPrintf("  %s failed\n", funcName);
    return 0;
  }

  return 1;
}

int loadDynamicLibs(paramParser *p, d2kDynamicLibType t) {
  if (!p->pushContext("libraries", 1)) return 1;

  const bool forEval = t == INITIALIZE_EVAL_TYPES;
  int retval = 1;

  // libraries with any name
  for (int i = 0; retval && i < p->numElements("libraries"); i++) {
    p->pushElement("libraries", i);
    const char *libName;
    const char *funcName =
        forEval ? "initializeUserEvalDB_C" : "initializeUserPMDB_C";
    p->getString("initFunc", funcName, 1);
    if (!p->getString("name", libName) || !loadDynamicLib(libName, funcName)) {
      logError("loadDynamicLibs");
      logPrintf("  can't load library %d\n", i);
      retval = 0;
    }
    p->popContext();
  }

  // plugins, which follow our naming scheme
  std::vector<std::string> plugins;
  p->getStrings("plugins", plugins, 1);
  for (const std::string &plugin : plugins) {
    if (!retval) break;
    const std::string libName =
        "libsyn" + plugin + (forEval ? "Eval.so" : "PM.so");
    const std::string funcName =
        "initializeUser" + plugin + (forEval ? "EvalDB_C" : "PMDB_C");
    if (!loadDynamicLib(libName.c_str(), funcName.c_str())) {
      logError("loadDynamicLibs");
      logPrintf("  can't load plugin %s\n", plugin.c_str());
      retval = 0;
    }
  }

  // other functions to call
  std::vector<std::string> auxFuncs;
  p->getStrings("auxFuncs", auxFuncs, 1);
  for (const std::string &funcName : auxFuncs) {
    if (!retval) break;
    if (!loadDynamicLib(NULL, funcName.c_str())) {
      logError("loadDynamicLibs");
      logPrintf("  failed to execute auxFunc %s\n", funcName.c_str());
    }
  }

  p->popContext();
  return retval;
}
