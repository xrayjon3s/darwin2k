int whichTest = 4;
double endTime = 20.0;
double dt = 0.05;
int testSize = 1;
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;
int addJointLimits = 1;
int armLength = 40;
int useDisplay = 1;
int addJointLimitConstraints = 1;

int freeBase = 0;
int startPaused = 0;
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

int addJointLimits = 0;
double viscousFriction = 0.01;
double dryFriction = 0.01;
double inertia = 0.1;


#dynoGLDisplay
int drawWorldAxes = 0;
int verboseLevel = 1;
int useLowDetail = 1;
int smoothShading = 1; 
double eyePosX = 8.0;
double eyePosY = 8.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = -6.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;
double backgroundR = 0.0;
double backgroundG = 0.0;
double backgroundB = 0.0;
double farClip = 200;

#dynamicSystem
char solverContext[8000] = "rk4";

#rk4
double tol = 1e-3;
