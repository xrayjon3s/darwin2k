#include <systemIncs.h>

#include <stdarg.h>
#include <log.h>

static int bombOnError = 0;
static int bombOnWarning = 0;
static int logFileSet = 0;

FILE *logFP = stdout;

void setBombOnError(int flag) {
  bombOnError = flag;
}

void setBombOnWarning(int flag) {
  bombOnWarning = flag;
}

int openLogFile(const char *filename) {
  logFP = fopen(filename, "w");
  if (!logFP) {
    printf("Couldn't open log file %s\n", filename);
    logFP = stdout;
    return 0;
  }

  logFileSet = 1;

  return 1;
}

void closeLogFile(void) {
  if (logFP && logFileSet) {
    fclose(logFP);
    logFP = NULL;
  }
}

void logPrintf(const char *fmt, ...) {
  va_list args;

  va_start(args, fmt);
  vprintf(fmt, args);
  if (logFileSet && logFP) {
    vfprintf(logFP, fmt, args);
    fflush(logFP);
  }
}

void _logError(const char *fmt, ...) {
  if (bombOnError) *((long *)0) = 69;
  va_list args;

  va_start(args, fmt);
  vprintf(fmt, args);
  if (logFileSet && logFP) {
    vfprintf(logFP, fmt, args);
    fflush(logFP);
  }
}

void _logWarning(const char *fmt, ...) {
  if (bombOnWarning) *((long *)0) = 69;
  va_list args;

  va_start(args, fmt);
  vprintf(fmt, args);
  if (logFileSet && logFP) {
    vfprintf(logFP, fmt, args);
    fflush(logFP);
  }
}


