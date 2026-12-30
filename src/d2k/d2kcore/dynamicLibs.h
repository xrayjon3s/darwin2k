#ifndef INCdynamicLibs_h
#define INCdynamicLibs_h

class paramParser;

typedef enum { INITIALIZE_EVAL_TYPES, INITIALIZE_PM_TYPES } d2kDynamicLibType;

int loadDynamicLib(const char *lib, const char *funcName);
int loadDynamicLibs(paramParser *p, d2kDynamicLibType t);

#endif /* INCdynamicLibs_h */
