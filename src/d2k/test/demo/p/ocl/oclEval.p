#evaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;

int startPaused = 1;

int numEndPoints = 1;
enum checkSelfCollisions {CD_ALL, CD_IGNORE_JOINTS, CD_NONE} = CD_ALL;
int checkExternalCollisions = 1;
int readObstacles = 1;
char obstacleFile[80] = "p/oclObs";

/*	
 * simController info
 */
double maxDt = 0.02;
double maxVel = 2.0;
double travelVel = 3.0;
double dt = 0.02;
double simTimeout = 60.0;
double maxRealtime = 10.0;

/*
 * base info
 */
int numBasePoses = 1;
int baseFixed = 1;
double baseCost = 1.0;
double originPosX = 0.0;
double originPosY = 0.0;
double originPosZ = 0.0;
double originOrientationR = 1.0;
double originOrientationI = 0.0;
double originOrientationJ = 0.0;
double originOrientationK = 0.0;

int doBaseMoves = 0;

/*
 * base pose finding info
 *
 * NOTE: for each path, ld should be > posThresh1 and angleTol should be
 *       > orientationThresh1
 */
double chainCost = 1.0; 
double simChainCost = 1.0;
double posThresh0 = 0.1; 
double posThresh1 = 0.001; 
double posThresh2 = 0.001;
double orientationThresh0 = (1.0*TO_RAD);
double orientationThresh1 = (0.1*TO_RAD);
double orientationThresh2 = (0.01*TO_RAD);

/*	
 * simController info
 */
double maxDt = 0.05; 
double maxTipVel = 0.5;
double maxTipOmega = (M_PI/2.0);
double maxJointVel = (M_PI*1.0);
double travelVel = 3.0; 
double dt = 0.1;
double simTimeout = 30.0;

#oclEvaluator
double payloadMass = 23000.0;
