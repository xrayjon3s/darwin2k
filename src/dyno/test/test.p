int whichTest = 3;

double dt = 0.03;
int testSize = 4;
int useDisplay = 1;
int solverVerboseLevel = 1;
int dsVerboseLevel = 0;
int mechVerboseLevel = 0;
int dynamicVerboseLevel = 0;
int svalVerboseLevel = 0;
int constraintVerboseLevel = 1;
int constraintBreakpoint = -1;
int intersectVerboseLevel = 0;
int freeBase = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;

double initQR = 0.8;
double initQI = 0.6;
double initQJ = 0;
double initQK = 0;

double initPosX = 0;
double initPosY = 0;
double initPosZ = 1.5;

double viscousFriction = -100;
double dryFriction = -200;
double inertia = -100;

int addTimer = 0;
int printState = 0;

/* obstacle stuff */
int readObstacles = 1;
int dcAddLinks = 1;
char obstacleFilename[80] = "obs.dat";

int lockJoint = -1;
int addJointLimits = 0;

/* spring stuff */
int useSpring = 0;
double springAnchorX = 2.5;
double springAnchorY = 2.5;
double springAnchorZ = 4.0;
double restLength = 2;
double kp = 300;
double kv = 100;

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
double backgroundR = 0.1;
double backgroundG = 0.1;
double backgroundB = 0.3;
