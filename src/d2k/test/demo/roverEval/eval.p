char simType[80] = "roverEvaluator";
char componentDBFilename[200] = "componentDB";
double dynoJointVelTol = 0.05; 

int numTrials = 1;
int useDisplay = 1;
double endTime = 10.0;

int useKinematicFriction = 0;
int lowDetailTubeNumSides = 12;
int collisionVerboseLevel = 0;
int mechVerboseLevel = 0;
int dynamicVerboseLevel = 0;
int contactVerboseLevel = 0;
int gldispVerboseLevel = 2;

/**********************************************************************/
int numTaskParams = 0;

char taskParamComponentLabel0[80] = "controller";
char taskParamVariableName0[80] = "ka";

char taskParamComponentLabel1[80] = "controller";
char taskParamVariableName1[80] = "kv";

char taskParamComponentLabel2[80] = "controller";
char taskParamVariableName2[80] = "kvi";

char taskParamComponentLabel3[80] = "controller";
char taskParamVariableName3[80] = "kHeading";

/**********************************************************************/
#libraries
int numLibs = 1;
char libraryName0[80] = "libsynEvalRover.so";

/**********************************************************************/
#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

/**********************************************************************/
#rungeKutta4
double maxDt = 0.03;
double minDt = 1e-5;
double tol = 1e-4;
int maxSteps = 10;
int verboseLevel = 1;

/**********************************************************************/
#synGLDisplay
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 0;
double eyePosX = 10.0;
double eyePosY = 10.0;
double eyePosZ = 5.0;
double lookAtX = 0.0;
double lookAtY = 10.0;
double lookAtZ = 0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 45.0;
double nearClip = 0.5;
double farClip = 40;
float backgroundR = 0.6;
float backgroundG = 0.6;
float backgroundB = 0.8;
int xsize = 300;
int ysize = 300;
int relativeToBase = 0;
int displayConnectionForces = 0;
double forceScale = 0.01;
double momentScale = 0.0;

#synGLDisplay2
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 2;
double eyePosX = 0.0;
double eyePosY = 1.0;
double eyePosZ = 0.75;
double lookAtX = 0.0;
double lookAtY = 2.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 80.0;
double nearClip = 0.05;
double farClip = 40;
float backgroundR = 0.6;
float backgroundG = 0.6;
float backgroundB = 0.8;
int xsize = 640;
int ysize = 480;
int relativeToBase = 1;

/**********************************************************************/
#evaluator  
int verboseLevel = 0;
int numComponents = 3;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.06;
int recordFrames = 0;
char animBaseName[80] = "/home/cleger/movie/roverMovie";
int newEvComponentSpec = 1;
int useDynamicSimulation = 1;
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -9.8;

/**********************************************************************/
#roverEvaluator
char testCaseFile[200] = "testCases.p";
double maxTotalTime = 100.0;

/**********************************************************************/
#component0
char class[80] = "roverController";
char label[80] = "controller";
int enabled = 1;
int verboseLevel = 1;
double maxDt = 0.03;
int alwaysUpdate = 1;
int useMassProportionalGains = 1;
double ka = 5.0;  
double kv = 2.0;  
double ks = 0.0;
double kvi = 1.0; 
double kvt = 0.0;
enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = DRIVE;
double accMax = 1.0;
double speed = 0.1;
double radius = 0.0;
double goalX = 0;
double goalY = (14+1.0);
double kHeading = 40.0;

/**********************************************************************/
#component1
char class[80] = "terrainModel";
char label[80] = "terrainModel";
int verboseLevel = 0;
int enabled = 1;
int checkLinkCollisions = 1;
double kr = 0;
double kp = -2000;
double muS = 0.8;
double muD = 0.7;
double tol = 0.01;
char defaultMaterial[80] = "weakSoil";

/**********************************************************************/
#component2
char class[80] = "terrainGenerator";
char label[80] = "terrainGenerator";
int verboseLevel = 1;
int enabled = 1;
enum mode { FROM_EVALUATOR, FLAT, SINUSOID, RANDOM } = FROM_EVALUATOR;
double originX = -5;
double originY = 0;
double originZ = 0;
double rz = 0;
double flatLength = 0;


/**********************************************************************/
#weakSoil
enum materialType {ROCK, SOIL, SNOW} = SOIL;
double grainSize = 1e-6;
double bulkDensity = 1000;
double cohesion = 1.6;
int cohesionlessSinkage = 1;
double internalFriction = 15.0;
double gravity = 9.8;
double Nc = 0.0;
double Nq = 3.5;
double Ng = 1.0;
