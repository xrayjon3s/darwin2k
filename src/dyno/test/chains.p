/* 16 long arms that hang from fixed bases and swing under gravity.  Try it
   with: mtestView chains.p.  hair.p is the same with one arm. */
int whichTest = 4;
double endTime = 45.0;
double dt = 0.03;
int testSize = 4;
int startPaused = 0;
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;
int armLength = 8;

int dynamicVerboseLevel = 0;
int mechVerboseLevel = 0;
int constraintVerboseLevel = 0;
int constraintApplyImpluses = 1;

int freeBase = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;

double initQR = 0.8;
double initQI = 0.5;
double initQJ = 0;
double initQK = -0.5;

double initPosX = -0.2;
double initPosY = 0.3;
double initPosZ = 1.5;

int addJointLimits = 1;
double viscousFriction = 0.02;
double dryFriction = 0.02;
double inertia = 0.1;


#dynoGLDisplay
int drawWorldAxes = 1;
int verboseLevel = 1;
int useLowDetail = 0;
int smoothShading = 1; 
double eyePosX = 4.5;
double eyePosY = 5.0;
double eyePosZ = 1.0;
double lookAtX = 0.75;
double lookAtY = 0.75;
double lookAtZ = -0.7;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;
double backgroundR = 0.0;
double backgroundG = 0.0;
double backgroundB = 0.0;
double farClip = 200;

#rk
int verboseLevel = 0;
