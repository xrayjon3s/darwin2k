char evalType[80] = "evaluator";

int dynamicVerboseLevel = 1;
int constraintVerboseLevel = 1;
int lowDetailTubeNumSides = 12;
int svdVerboseLevel = 1;
int constraintUseDonlp2 = 0;

int patchVerboseLevel = 1;
int patchBreakpoint = -365000;
int patchWriteFiles = 0;
int intersectVerboseLevel = 1;

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -15015;

int useDisplay = 1;
double endTime = 12.0;
double gX = 0.0;
double gY = 0.0;
double gZ = -9.8;

/* 45 degree angle - good for rampMap */
/*
double initX = -2;
double initY = -2.5;
double initZ = 3.2;
double initR = 0.9239;
double initI = -0.3826;
double initJ = 0.0;
double initK = 0.0;
*/

/* for rampMap2 */
double initX = -2;
double initY = -2.5;
double initZ = 3.75;    /* use 3.55 when map is not rotated */
double initR = 0.9659;
double initI = -0.2588;
double initJ = 0.0;
double initK = 0.0;



double displayDt = 0.03; /* was 0.03 */
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/movie/ramp";
int addJointConstraints = 0;
int lowDetailDisplay = 0;
double kp = 10000.0;
double kv = 1000.0;  

#synGLDisplay
int verboseLevel = 2;
int useLowDetail = 0;
int smoothShading = 1; 
double eyePosX = 1.5;
double eyePosY = 7.0;
double eyePosZ = 2.0;
double lookAtX = -1.0;
double lookAtY = 3.0;
double lookAtZ = 1.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;

#evaluator  
int numComponents = 4;
int PElowDetailDisplay = 0;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int recordFrames = 1;
char animBaseName[80] = "/user/blah/hopperAnim";
int verboseLevel = 1;
int newEvComponentSpec = 1;
int numTaskParams = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.01;
double minDt = 1e-5;
double tol = 1e-5;
int maxSteps = 20;
int useDynamics = 1;
int verboseLevel = 1;

#evComponent1
char class[80] = "roverController";
int enabled = 0;
int verboseLevel = 1;
double g = 9.8;
double mu = 0.5;
double ka0 = 0.0;
double kv0 = 0.0;
double ks0 = 0.0;


#evComponent2
char class[80] = "rigidTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.4;
double muD = 0.35;
double tol = 0.005;

#evComponent3
char class[80] = "collisionDetector";
char label[80] = "terrainIntersector";
int verboseLevel = 1;
int enabled = 1;
enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_NONE;
int checkExternalCollisions = 1;
int checkJointLimits = 0;
int readObstacles = 1;
int createITris = 1;
int addCfgLinks = 0;
char obstacleFilename[80] = "rampPoly";
