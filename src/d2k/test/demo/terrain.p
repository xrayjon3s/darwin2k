char evalType[80] = "d2kSimulator";
char componentDBFilename[80] = "componentDB";
int useFeatherstone = 1;
int useFeatherstoneConstraints = 1;
int addJointLimitConstraints = 1;
int mechVerboseLevel = 0;
int dynamicVerboseLevel = 0;

#libraries
char plugin0[80] = "demo";
char auxFunc0[80] = "glDisplayInit";


#cfg0
double initPosX = 0;
double initPosY = 2.0;
double initPosZ = 2.0;    
double initQR = 1;
double initQI = 0;
double initQJ = 0;
double initQK = 0;

#dynamicSystem
int ticksPerSecond = 1000;
char solverContext[100] = "rungeKutta4";

#rungeKutta4
double maxDt = 0.03;
double minDt = 1e-5;
double tol = 1e-3;
int maxSteps = 20;
int verboseLevel = 1;

#synGLDisplay
int verboseLevel = 1;
int useLowDetail = 1;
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

#d2kSimulator
double endTime = 10.0;
int useDisplay = 1;

int verboseLevel = 0;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -2.0;


#component0
int enabled = 1;
char class[80] = "pidController";
double kp = 10;
double kd = 0;
int alwaysUpdate = 1;
int verboseLevel = 0; 
double maxDt = 0.03;

#component1
char class[80] = "terrainModel";
char label[80] = "terrain";
int verboseLevel = 0;
int enabled = 1;
double kr = 0;
double kp = -2000;
double muS = -0.7;
double muD = -0.6;
double tol = 0.005;
char terrainFilename[80] = "randTerrain";

#component2
char class[80] = "jointLocker";
int enabled = 1;
int lockRevoluteJoints = 1;
int lockPrismaticJoints = 0;

#component3
char class[80] = "hexDemoStuff";
int enabled = 1;
double kp = 2000.0;
double kv = 100.0;
/* each leg is an ideal spring and damper, without the friction of its motor
   and lead screw */
int idealLegs = 1;

#component4
char class[80] = "glDisplayHook";
char label[80] = "masterDisplay";
int startPaused = 1;




