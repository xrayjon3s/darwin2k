char evalType[80] = "evaluator";

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -7;
int lowDetailTubeNumSides = 6;

int lockRevoluteJoints = 1;
int useKinematicFriction = 0;
int addDynamicJointFriction = 0;
int addJointLimitConstraints = 1;
int addStaticJointFriction = 0;

int componentVerboseLevel = 1;
int constraintVerboseLevel = 0;
int dynamicVerboseLevel = 1;
int cfgVerboseLevel = 1;
int patchVerboseLevel = 1;

/* for flatTerrain 
double gX = 0.0;
double gY = 0.0;
double gZ = -3.0;
double initX = 1.2;
double initY = -2.0;
double initZ = 0.3; 
*/

/* for randTerrain */
double initX = 0.0;
double initY = 4.0;
double initZ = 0.7; 

double initR = 0.95;
double initI = 0.05;
double initJ = 0.0;
double initK = 0.0;

double displayDt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
int addJointConstraints = 1;
double kp = 20000.0;
double kv = 200.0;  
double endTime = 10.0;
int useDisplay = 1;

#dynamicSystem
int ticksPerSecond = 1000;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.005;
double minDt = 1e-5;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

#synGLDisplay
int verboseLevel = 2;
int useLowDetail = 0;
int smoothShading = 1; 

float backgroundR = 1.0;
float backgroundG = 1.0;
float backgroundB = 1.0;

double eyePosX = -5.0;
double eyePosY = 7.0;
double eyePosZ = 4.0;
double lookAtX = 0.0;
double lookAtY = 3.0;
double lookAtZ = 0.7;

double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;

#evaluator  
int verboseLevel = 1;
int numComponents = 2; 
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 1;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
int newEvComponentSpec = 1;
int numTaskParams = 0;
int useDynamicSimulation = 1;
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -3.0;


#evComponent0
int enabled = 1;
char class[80] = "pidController";
double kp = 10;
double kd = 0;
int alwaysUpdate = 1;
int verboseLevel = 1; 
double maxDt = 0.005;

#evComponent1
char class[80] = "terrainModel";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.8;
double muD = 0.5;
double tol = 0.01;
char terrainFilename[80] = "randTerrain";

