#evaluator 
double TO_RAD = 0.017453293;
double M_PI = 3.1415;

int startPaused = 1;

enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_IGNORE_JOINTS; 
int checkExternalCollisions = 1;
int readObstacles = 0;
char obstacleFile[80] = "p/manipObs";

/*	
 * simController info
 */
double maxDt = 0.01;
double dt = 0.01;
double simTimeout = 40.0;
double maxRealtime = 10.0;
double travelVel = 3.0;
double maxTipVel = 0.5;
double maxTipOmega = (M_PI/4.0);
double maxJointVel = (M_PI/4.0);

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

/*
 * path info
 */
int numPaths = 1;
int numEndPoints = 1;

/* 
 * motionPlanner info
 */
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

#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;

int readPlannerObstacles = 0;
int useDynamicSimulation = 1;
double dynamicErrorTol = 0.001; 

#Path_0_0
double M_PI = 3.1415;
double TO_RAD = 0.017453293;
int np = 20;
int useMaxV = 1;
double payloadMass = 5.0;
double ks = 100.0;
double kd = 10.0;
double qks = 30.0;
double qkd = 11.0;
double em = 0.0;
double ld = 0.001; 
double angleTol = (3.0*TO_RAD);
double maxVelocity = 1.0;
double maxOmega = (45*TO_RAD);
double maxAcc = 100.0;
double maxVThresh = 0.03;
char pathFilename[80] = "/user/blah/p/manipPath0-0";

