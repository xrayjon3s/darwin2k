#ifndef INCroverEval_h
#define INCroverEval_h

#include <evaluator.h>

class terrainParams {
public:
  int type;
  double w;
  double l;
  int nx;
  int ny;
  double flatHeight;
  double blendDist;
  double zorigin;

  union {
    // for flat terrain
    double h;
    struct {
      // for sinusoidal terrain
      double xWavelen, yWavelen;
      double xAmp, yAmp;
      double xPhase, yPhase;
      int funcMode;
    } s;
    struct {
      // for random terrain
      int nsamp;
      double exponent;
      double max;
    } r;
  };
};

//////////////////////////////////////////////////////////////////////
//
// roverEvaluator
//
// expects to find the following evComponents in the .p file:
//   - collisionDetector w/ label "terrainIntersector"
//   - collisionDetector w/ label "collisionDetector"
//   - a DEsolver
//   - a terrainModel
//   - a terrainGenerator (optional)
//
//////////////////////////////////////////////////////////////////////
class roverEvaluator : public evaluator {
public:
  roverEvaluator(void);
  ~roverEvaluator(void);

  // parameters
  ptrList tparams;           // list of terrain parameters
  int addLimitConstraints;   // for dynamic simulation
  double gravity;
  quaternion initQ;
  triple initPos;
  vector initState;
  cdPolyhedronObstacle *o;
  double goalY;
  double maxTimePerMap;

  // evComponents
  terrainModel *tmodel;
  terrainGenerator *tgen;  
  collisionDetector *tcd;  // for terrain contact
  collisionDetector *cd;   // for normal use
  DEsolver *solver;

  MAKE_COVER_FUNCTIONS(roverEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  //////////////////////////////
  // new methods for this class
  //////////////////////////////

  int simulateDriving(void);
  int resetRoverAndTerrain(terrainParams *p);

  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentInit(void);
  virtual int init(configuration *cfg);
  virtual int setVariables(const ptrList *taskParams);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
};

#endif /* INCroverEval_h */
