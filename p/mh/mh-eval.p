#evaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;

double maxRealtime = 30.0;

/*	
 * simController info
 */
double maxDt = 0.03;
double maxVel = 1.0;
double travelVel = 3.0;
double dt = 0.03;
double simTimeout = 30.0;

/*
 * base info
 */
int numBasePoses = 2;
int baseFixed = 0;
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
int numEndPoints = 1;

/* 
 * motionPlanner info
 */
int doBaseMoves = 1;
double centerX = 3.0;
double centerY = 2.0;
double centerZ = 0.0;
double size = 10.0;
double resolution = 0.3;
double angularResolution = (12.0*TO_RAD);

/*
 * base pose finding info
 *
 * NOTE: for each path, ld should be > posThresh1 and angleTol should be
 *       > orientationThresh1
 */
double chainCost = 10.0; 
double simChainCost = 10.0;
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
double maxTipVel = 1.0;
double maxTipOmega = (M_PI/2.0);
double maxJointVel = (M_PI/4.0);
double travelVel = 3.0;
double dt = 0.03;
double simTimeout = 30.0;

#pathEvaluator
double TO_RAD = 0.017453293;
double M_PI = 3.1415;

int readObstacles = 1;
char obstacleFile[100] = "p/test.obs";

#Path_0_0
double TO_RAD = 0.017453293;
int np = 7;
int useMaxV = 1;
double payloadMass = 2500.0;
double ks = 400.0;
double kd = 40.0;
double qks = 30.0;
double qkd = 11.0;
double em = 0.0;
double ld = 0.01;
double angleTol = (10.0*TO_RAD);
double maxVelocity = 2.0;
double maxOmega = 3.14;
double maxAcc = 600.0;
double maxVThresh = 0.03;
char pathFilename[80] = "p/path0-0";

#Path_0_1
double TO_RAD = 0.017453293;

int np = 10;
int useMaxV = 1;
double payloadMass = 2500.0;
double ks = 400.0;
double kd = 40.0;
double qks = 30.0;
double qkd = 11.0;
double em = 0.0;
double ld = 0.005;
double angleTol = (10.0*TO_RAD);
double maxVelocity = 2.0;
double maxOmega = 3.14;
double maxAcc = 600.0;
double maxVThresh = 0.03;
char pathFilename[80] = "p/path0-1";





