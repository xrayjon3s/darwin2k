char evalType[80] = "d2kSimulator";
char componentDBFilename[80] = "p/newDB";
double dynoJointVelTol = 0.05;

int lowDetailTubeNumSides = 12;
int collisionVerboseLevel = 0;
int gldispVerboseLevel = 2;
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;

int lowDetailDisplay = 0;
double kp = 10000.0;
double kv = 1000.0;  

#libraries
char auxFunc0[80] = "glDisplayInit";

#cfg0
double initPosX = 0;
double initPosY = 2.5;
double initPosZ = 2.2;    
double initQR = 1.0;
double initQI = 0.0;
double initQJ = 0.0;
double initQK = 0.0;

#dynamicSystem
int ticksPerSecond = 100;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.03;
double minDt = 1e-5;
double tol = 1e-2;
int maxSteps = 10;
int verboseLevel = 1;

#synGLDisplay
int useLowDetail = 1;
int smoothShading = 1; 
int verboseLevel = 2;
double eyePosX = -8.0;
double eyePosY = 18.0;
double eyePosZ = 3.0;
double lookAtX = 0.0;
double lookAtY = 7.0;
double lookAtZ = 2.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 45.0;
double nearClip = 0.5;
double farClip = 40;
float backgroundR = 0.6;
float backgroundG = 0.6;
float backgroundB = 0.8;

#d2kSimulator
int useDisplay = 1;
int verboseLevel = 2;
int numComponents = 2;
double maxRealtime = 120.0;
double simTimeout = 15.0;  
int startPaused = 1;
double dt = 0.06;
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -3.8;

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
double ks = 5.0;
double kvt = 50.0;
double kvi = 1.0;
enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = DRIVE;
double accMax = 2.0;
double speed = 2.0;
double radius = 0.0;
double goalX = 0;
double goalY = 10.5;
double kHeading = 20.0;

#component1
char class[80] = "terrainModel";
char label[80] = "terrain";
int verboseLevel = 1;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = 0.8;
double muD = 0.7;
double tol = 0.01;
char terrainFilename[80] = "randTerrain2";

#component2
char class[80] = "glDisplayHook";
char label[80] = "masterDisplay";
int enabled = 1;
