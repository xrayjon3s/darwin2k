#ifndef INCcommands_h
#define INCcommands_h

#include <jsonReader.h>
#include <jsonValue.h>

/** Carries out one request, e.g. {"command": "check", "configuration": ...};
 * docs/agents.md describes them. Returns the result, or null if there was an
 * error. Errors in the request are added to it; others are printed with
 * logError().
 *
 * Changes global variables, so it has to run in a process of its own.
 */
json::Value runCommand(const json::Reader &request);

/// makes the types of modules, metrics, and so on known
void initializeCommands(void);

#endif /* INCcommands_h */
