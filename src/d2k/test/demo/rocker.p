char evalType[80] = "evaluator";


int useDisplay = 1;
double endTime = 10.0;
double gX = 0.0;
double gY = 0.0;
double gZ = -9.8;

double initX = 0;
double initY = 0;
double initZ = 0.5;    
double initR = 1;
double initI = 0;
double initJ = 0;
double initK = 0;



double displayDt = 0.03; /* was 0.03 */
int recordFrames = 0;
char animBaseName[80] = "/user/blah/redneck/temp/movie/rb3";
int addJointConstraints = 0;  /* DUH */
int lowDetailDisplay = 0;
double kp = 10000.0;
double kv = 1000.0;  

#synGLDisplay
int useLowDetail = 0;
int smoothShading = 1; 
int verboseLevel = 2;
double eyePosX = 5.0;
double eyePosY = 5.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = 0.0;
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
int cfgDynamicVerboseLevel = 1;
int lowDetailTubeNumSides = 12;
int numTaskParams = 0;

int patchVerboseLevel = 1;
int patchBreakpoint = -10013;
int patchWriteFiles = -2;
int intersectVerboseLevel = 1;

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -6914;
int constraintUseIter = 0;
int constraintVerboseLevel = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.01;
double minDt = 0.001;
double tol = 1e-5;
int maxSteps = 500;
int useDynamics = 1;
char controllerLabel[80] = "controller";
int verboseLevel = 1;

#evComponent1
char class[80] = "roverController";
char label[80] = "controller";
int enabled = 1;
int verboseLevel = 1;
double g = 9.8;
double mu = 0.5;
double ka0 = 1.0;
double kv0 = 0.5;
double ks0 = 0.0;
enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = SEEK_GOAL;
double speed = 1.0;
double radius = 0.0;
double goalX = 0;
double goalY = 10.5;
double kHeading = 20.0;

#evComponent2
char class[80] = "rigidTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.8;
double muD = 0.7;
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
char obstacleFilename[80] = "randTerrain";
