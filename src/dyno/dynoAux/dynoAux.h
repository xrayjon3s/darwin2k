#ifndef INCdynoAux_h
#define INCdynoAux_h

#ifdef D2K_INTERNAL
#include <dynoGeometry.h>
#else
#include <dyno/dynoGeometry.h>
#endif

class dynoContactor;
class dynamicSystem;

//////////////////////////////////////////////////////////////////////
//
// data types and variables
//
//////////////////////////////////////////////////////////////////////

class daObsStruct {
public:
  double muS, muD;
  mpoly *mp;

  daObsStruct(mpoly *MP, double ms, double md) {
    mp = MP; muS = ms; muD = md;
  }
}; 


//////////////////////////////////////////////////////////////////////
//
// global functions
//
//////////////////////////////////////////////////////////////////////

dynoContactor *daInitializeObstacles(dynamicSystem *ds, const char *filename);
ptrList *daReadObstacle(FILE *fp);
ptrList *daReadObstacles(const char *filename);

#endif /* INCdynoAux_h */
