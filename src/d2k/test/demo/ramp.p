char evalType[80] = "evaluator";
double dynoJointVelTol = 0.05;

int addJointLimitConstraints = 0;
int useDisplay = 1;
double endTime = 20.0;

/* 45 degree angle - good for rampMap */
double initX = -2;
double initY = -2.5;
double initZ = 3.0;
double initR = 0.9239;
double initI = -0.3826;
double initJ = 0.0;
double initK = 0.0;


int lowDetailTubeNumSides = 12;
int constraintVerboseLevel = 0;

double displayDt = 0.02; /* was 0.03 */
int recordFrames = 0;
char animBaseName[200] = "/home/cleger/movie/ramp/ramp";
int addJointConstraints = 0;
int lowDetailDisplay = 0;
double kp = 10000.0;
double kv = 1000.0;  


#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.01;
double minDt = 1e-5;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

#synGLDisplay
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 2;
double eyePosX = 2.0;
double eyePosY = 8.0;
double eyePosZ = 2.0;
double lookAtX = -4.0;
double lookAtY = 0.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 65.0;
float backgroundR = 1.0;
float backgroundG = 1.0;
float backgroundB = 1.0;
int xsize = 500;
int ysize = 500;

#evaluator  
int verboseLevel = 1;
int numComponents = 2;
int PElowDetailDisplay = 0;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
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
double gravityZ = -3.68;

#component0
char class[80] = "roverController";
char label[80] = "controller";
int enabled = 1;
int verboseLevel = 1;
double maxDt = 0.03;
int alwaysUpdate = 1;
double g = 9.8;
double mu = 0.5;
double ka = 50.0;
double kv = 50.0;
double ks = 0.0;
double kvi = 50;
double kvt = 10.0;
enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = DRIVE;
double accMax = 10.0;
double speed = 5.0;
double radius = 0.0;
double goalX = 0;
double goalY = 10.5;
double kHeading = 20.0;

#component1
char class[80] = "terrainModel";
char label[80] = "terrain";
int verboseLevel = 0;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.6;
double muD = 0.5;
double tol = 0.008;
char terrainFilename[80] = "rampPoly";
