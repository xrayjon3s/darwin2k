#ifndef INCantennaEvaluator_h
#define INCantennaEvaluator_h

#include <evaluator.h>	

class antennaChassis;

class antennaEvaluator : public evaluator {
  virtual void doCleanup(int deletingThis = 0);
public:
  double terrainAmplitudeL;
  double terrainAmplitudeR;
  double terrainWavelengthL;
  double terrainWavelengthR;
  double *az, *el;
  int numTargets;
  antennaChassis *base;
  
  antennaEvaluator(void);
  ~antennaEvaluator(void);
  
  MAKE_COVER_FUNCTIONS(antennaEvaluator);

  int readParams(const char *filename);
  void setupPaths(void);

  // functions for initializing/cleaning up after each evaluation
  virtual int init(configuration *Cfg);
  
  // class-specific functions
  void evaluateConfiguration(void);
  
  // display functions
  virtual BodySystem *createBodySystem(void);
  virtual int usingDisplay(void);
  void initDisplay(void);
  void cleanupDisplay(void);
};

void setTerrainParameters(int,
			  double AmpL, double LambdaL,
			  double AmpR, double LambdaR,
			  double Wheelbase, double Radius,
			  double Width);
void computeVehiclePose(double &xl, double &xr, 
			double &roll, double &pitch, double &yaw,
			double &rollDot, double &pitchDot, double &yawDot,
			double velocity, 
			double dt);
#endif /* INCantennaEvaluator_h */
