char evalType[80] = "evaluator";

int lowDetailTubeNumSides = 16;
int useFeatherstone = 0;
int useFeatherstoneConstraints = 0;
int addJointLimitConstraints = 1;
int addStaticJointFriction = 0;
int addDynamicJointFriction = 1;
int addRigidConstraint = 1;

int solverVerboseLevel = 1;
int componentVerboseLevel = 1;
int constraintVerboseLevel = 1;
int dynamicVerboseLevel = 1;
int svdVerboseLevel = 0;

double displayDt = 0.06;
double endTime = 10.0;
int useDisplay = 1;

double initQR = 0.7071;
double initQI = 0.7071;
double initQJ = 0.0;
double initQK = 0.0;

#libraries
char auxFunc0[80] = "glDisplayInit";

#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.03;
double minDt = 1e-5;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

#synGLDisplay
int verboseLevel = 2;
int useLowDetail = 1;
int smoothShading = 1; 
int drawWorldAxes = 0;
double eyePosX = 2.0;
double eyePosY = 2.0;
double eyePosZ = 0.5;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = -0.5;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;



#evaluator  
int verboseLevel = 2;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.06;
int newEvComponentSpec = 1;
int numTaskParams = 0;
double gravityX = 0;
double gravityY = 0;
double gravityZ = -9.8;
int useDynamicSimulation = 1;

/**********************************************************************/
#component0
char class[80] = "glDisplayHook";
char label[80] = "masterDisplay";
int startPaused = 1;
