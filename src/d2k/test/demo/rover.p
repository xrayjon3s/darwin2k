char evalType[80] = "d2kSimulator";
char componentDBFilename[80] = "componentDB";
double dynoJointVelTol = 0.05;

int useFeatherstone = 0;
int useFeatherstoneConstraints = 0;
int addJointLimitConstraints = 0;
int useDisplay = 1;
double endTime = 20.0;

int lowDetailTubeNumSides = 12;
int constraintVerboseLevel = 0;


double displayDt = 0.03;
double kp = 10000.0;
double kv = 1000.0;  

#libraries
char auxFunc0[80] = "glDisplayInit";

/**********************************************************************/
#cfg0
double initPosX = 0;
double initPosY = 1.5;
double initPosZ = 0.8;    
double initQR = 1;
double initQI = 0;
double initQJ = 0;
double initQK = 0;

/**********************************************************************/
#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

/**********************************************************************/
#rungeKutta4
double maxDt = 0.03;
double minDt = 1e-5;
double tol = 1e-4;
int maxSteps = 20;
int verboseLevel = 1;

/**********************************************************************/
#synGLDisplay
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 1;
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

/**********************************************************************/
#d2kSimulator
int verboseLevel = 1;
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

/**********************************************************************/
#component0
char class[80] = "roverController2";
char label[80] = "controller";
int verboseLevel = 3;
int enabled = 1;
int alwaysUpdate = 1;
double maxDt = 0.01;
/*char gainFilename[80] = "gains.dat";*/
double driveKp = 8;
double driveKv = 4;
double driveKvi = 0.2;
double driveKat = 4;
double driveKvt = 2;
double driveKvi = 0.1;
double driveMaxAcc = 6.28;

double steeringKp = 100;
double steeringKv = 30;
double steeringKi = 10.0;
double steeringKvt = 10.0;
double steeringKat = 10.0;
double steeringThresh = 8.0;

/**********************************************************************/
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

/**********************************************************************/
#component2
char class[80] = "glDisplayHook";
char label[80] = "masterDisplay";
int startPaused = 1;

/**********************************************************************/
#component3
char class[80] = "roverSequencer";
char sequenceFilename[80] = "roverCmds.dat";
int verboseLevel = 3;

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
