char evalType[80] = "evaluator";

int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -7;
int lowDetailTubeNumSides = 12;

int lockRevoluteJoints = 1;
int useKinematicFriction = 1;
int addDynamicJointFriction = 0;
int addJointLimitConstraints = 1;
int addStaticJointFriction = 0;

int componentVerboseLevel = 1;
int constraintVerboseLevel = 1;
int dynamicVerboseLevel = 1;
int cfgVerboseLevel = 1;

int useDisplay = 1;
/* for stumpy 
double gX = 0.99;
double gY = 0.0;
double gZ = -2.0;
double initX = 0.0;
double initY = 0.0;
double initZ = 0.0; 
*/

/* for hopper */
double gX = 0.0;
double gY = 0.0;
double gZ = -3.0;
double initX = 1.2;
double initY = -2.0;
double initZ = 0.3; 

double initR = 0.9900;
double initI = 0.0527;
double initJ = 0.0527;
double initK = 0.0;

/* 30 degree angle
double initR = 0.9659;
double initI = 0.2588;
double initJ = 0.0;
double initK = 0.0;
*/

double displayDt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
int addJointConstraints = 1;
double kp = 20000.0;
double kv = 100.0;  

#synGLDisplay
int verboseLevel = 2;
int useLowDetail = 0;
int smoothShading = 1; 

float backgroundR = 1.0;
float backgroundG = 1.0;
float backgroundB = 1.0;

double eyePosX = -1.0;
double eyePosY = 1.5;
double eyePosZ = 2.5;
double lookAtX = 1.2;
double lookAtY = -2.0;
double lookAtZ = 0.5;

double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;

#evaluator  
int verboseLevel = 1;
int numComponents = 7; 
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

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double tol = 1e-5;
int maxSteps = 20;
int useDynamics = 1;

#evComponent1
int enabled = 1;
char class[80] = "pidController";
double kp = 10;
double kd = 0;

#evComponent2
char class[80] = "compliantTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 0;
double kp = 100000;
double kv = -1;

#evComponent3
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

#evComponent4
char class[80] = "hexController";
int enabled = 0;
int verboseLevel = 1;
double stride = 0;
double bodyHeight = 0.75;
double stepHeight = 0;
double stepWidth = 0.6;
double vel = 0.5;
double acc = 2.0;
double tol = 0.01;
double vtol = 0.05;
double KImultiplier = 10.0;

#evComponent5
char class[80] = "rigidTerrain";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.8;
double muD = 0.5;
double tol = 0.005;

#evComponent6
char class[80] = "collisionDetector";
char label[80] = "foo";
int verboseLevel = 3;
int enabled = 1;
enum checkSelfCollisions {CD_ALL,CD_IGNORE_JOINTS,CD_NONE} = CD_NONE;
int checkExternalCollisions = 1;
int checkJointLimits = 0;
int readObstacles = 1;
int createITris = 1;
int addCfgLinks = 0;
char obstacleFilename[80] = "flatTerrain";
