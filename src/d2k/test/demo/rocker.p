char evalType[80] = "evaluator";
double dynoJointVelTol = 0.05;

int addJointLimitConstraints = 0;
int useDisplay = 1;
double endTime = 20.0;

double initX = 0;
double initY = 1.5;
double initZ = 0.5;    
double initR = 1;
double initI = 0;
double initJ = 0;
double initK = 0;

int lowDetailTubeNumSides = 12;
int constraintVerboseLevel = 0;


double displayDt = 0.03;
double kp = 10000.0;
double kv = 1000.0;  

#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.005;
double minDt = 1e-5;
double tol = 1e-5;
int maxSteps = 20;
int verboseLevel = 1;

#synGLDisplay
int useLowDetail = 1;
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
float backgroundR = 1.0;
float backgroundG = 1.0;
float backgroundB = 1.0;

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
double kv = 20.0;
double ks = 0.0;
double kvi = 20;
double kvt = 0.0;
enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = DRIVE;
double accMax = 3.0;
double speed = 1.5;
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
char terrainFilename[80] = "randTerrain";
char defaultSoil[80] = "rockMaterial";

#sandyMaterial
enum materialType {ROCK, SOIL, SNOW} = SOIL;
double grainSize = 1e-6;
double bulkDensity = 1000;
double cohesion = 0.4;
double internalFriction = 15.0;
double gravity = 9.8; 
double Nc = 0.0;
double Nq = 3.5;
double Ng = 1.0;

#rockMaterial
enum materialType {ROCK, SOIL, SNOW} = ROCK;
