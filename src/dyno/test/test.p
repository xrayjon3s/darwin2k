double endTime = 8;
int whichTest = 11;
int setVelocity = 0;
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;
int fudgeInertials = 1;
int dynamicVerboseLevel = 0;
int useDisplay = 1;
int mechVerboseLevel = 0;
int testSize = 1;
int armLength = 4;

double dt = 0.03;
int solverVerboseLevel = 0;
int dsVerboseLevel = 0;
int svalVerboseLevel = 0;
int constraintVerboseLevel = 0;
int constraintBreakpoint = -1080;
int intersectVerboseLevel = 0;
int contactVerboseLevel = 0;
int patchVerboseLevel = -3;
int patchBreakpoint = -2293;

int startPaused = 0;
int freeBase = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;
/*
double initQR = 0.8;
double initQI = 0.5;
double initQJ = 0;
double initQK = 0.5;
*/
/*
double initQR = 0.7071;
double initQI = 0.7071;
double initQJ = 0;
double initQK = 0;
*/
double initPosX = 0;
double initPosY = 0;
double initPosZ = 0;

double viscousFriction = 10;
double dryFriction = 10;
double inertia = -1;

int addTimer = 0;
int printState = 0;

/* obstacle stuff */
int readObstacles = 0;
int dcAddLinks = 0;
char obstacleFilename[80] = "obs.dat";
int useRolling = 0;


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
double farClip = 200.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;
double backgroundR = 0.0;
double backgroundG = 0.0;
double backgroundB = 0.0;

#dynamicSystem
int verboseLevel = 0;
char solverContext[80] = "rk";

#rk
int verboseLevel = 4;

