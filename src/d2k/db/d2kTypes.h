#ifndef INCd2kTypes_h
#define INCd2kTypes_h

#ifdef D2K_INTERNAL
# include <synDB.h>
#else
# include <darwin2k/synDB.h>
#endif


int initializeDB(dbInitFunc userInitFunc);
int initializeEvalDB(void);

#endif /* INCd2kTypes_h */
