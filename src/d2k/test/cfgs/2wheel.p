char evalType[80] = "evaluator";

int patchVerboseLevel = 1;
int patchBreakpoint = -1;
int patchWriteFiles = 0;
int intersectVerboseLevel = 0;

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -7257;

int useDisplay = 1;
double gX = 0.0;
double gY = 0.0;
double gZ = -3.0;
double initX = 1.0;
double initY = 1.0;
double initZ = 0.2; 

double initR = 0.7071;
double initI = 0.7071;
double initJ = 0.0;
double initK = 0.0;

double displayDt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
int addJointConstraints = 1;
int lowDetailDisplay = 0;
double kp = 10000.0;
double kv = 1000.0;  

#evaluator  
int numComponents = 6;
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
int constraintVerboseLevel = 3;
int numTaskParams = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;
int useDynamics = 1;

#evComponent1
char class[80] = "ffController";
int enabled = 0;
char label[80] = "controller";
int verboseLevel = 1;

double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;
double ignoreLimitThresh = 0.2;
double gradientStepSize = 0.02;

#evComponent2
char class[80] = "rigidTerrain";
char label[80] = "terrain";
int verboseLevel = 3;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.5;
double muD = 0.3;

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
char obstacleFilename[80] = "flatTerrain";
