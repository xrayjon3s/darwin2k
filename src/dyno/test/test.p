double endTime = 2.0;
int whichTest = 1;
int computeConnectionForces = 1;

double dt = 0.03;
int testSize = 2;
int useDisplay = 1;
int solverVerboseLevel = 1;
int dsVerboseLevel = 0;
int mechVerboseLevel = 0;
int dynamicVerboseLevel = 4;
int svalVerboseLevel = 0;
int constraintVerboseLevel = -5;
int constraintBreakpoint = -1080;
int intersectVerboseLevel = 0;
int contactVerboseLevel = 0;
int patchVerboseLevel = -3;
int patchBreakpoint = -2293;

int freeBase = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;

double initQR = 0.8;
double initQI = 0.6;
double initQJ = 0;
double initQK = 0;

double initPosX = -0.2;
double initPosY = 0.3;
double initPosZ = 1.5;

double viscousFriction = 10;
double dryFriction = 10;
double inertia = 2;

int addTimer = 0;
int printState = 0;

/* obstacle stuff */
int readObstacles = 0;
int dcAddLinks = 0;
char obstacleFilename[80] = "obs.dat";
int useRolling = 0;


int lockJoint = -1;
int addJointLimits = 1;

/* spring stuff */
int useSpring = 0;
double springAnchorX = 2.5;
double springAnchorY = 2.5;
double springAnchorZ = 4.0;
double restLength = 2;
double kp = 300;
double kv = 100;

#dynamicSystem
double maxDt = 0.03;
char solverContext[80] = "rungeKutta4";

#rungeKutta4
double tol = 1e-5;
double minDt = 1e-5;
double maxDt = 0.01;
int maxSteps = 20;

#dynoGLDisplay
int drawWorldAxes = 1;
int verboseLevel = 1;
int useLowDetail = 0;
int smoothShading = 1; 
double eyePosX = 2.0;
double eyePosY = 3.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;
double backgroundR = 0.0;
double backgroundG = 0.0;
double backgroundB = 0.0;
