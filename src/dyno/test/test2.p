int whichTest = 2;
double endTime = 6.0;
double dt = 0.03;
int testSize = 1;
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;
int armLength = 2;
int useDisplay = 1;
int fudgeInertials = 1;
int setVelocity = 0;

int dynamicVerboseLevel = 0;
int mechVerboseLevel = 0;
int constraintVerboseLevel = 4;
int constraintApplyImpluses = 1;

int freeBase = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;

/*
double initQR = 0.7071;
double initQI = 0.7071;
double initQJ = 0;
double initQK = 0;
*/

double linkSizeX = 0.1;
double linkSizeY = 0.1;
double linkSizeZ = 1.95;
/*
double initQR = 0.8;
double initQI = 0.5;
double initQJ = 0;
double initQK = -0.5;
*/
double initPosX = 0;
double initPosY = 0;
double initPosZ = 0;

int addJointLimits = 1;
double viscousFriction = -0.02;
double dryFriction = -0.02;
double inertia = -0.1;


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
double farClip = 200;

#dynamicSystem
int verboseLevel = 0;
char solverContext[80] = "rk";

#rk
int verboseLevel = 4;
double tol = 1e-4;
