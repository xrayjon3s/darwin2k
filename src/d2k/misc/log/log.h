#ifndef INClog_h
#define INClog_h

extern FILE *logFP;

void setBombOnError(int onOff);
void setBombOnWarning(int onOff);
int openLogFile(const char *filename);
void closeLogFile(void);
void logPrintf(const char *fmt, ...);
void _logError(const char *fmt, ...);
void _logWarning(const char *fmt, ...);

#define logError(func) _logError("ERROR: %s, line %d in file %s:\n",\
                            func, __LINE__, __FILE__);
#define logWarning(func) _logWarning("WARNING: %s, line %d in file %s:\n", \
				   func, __LINE__, __FILE__);

#endif /* INClog_h */
