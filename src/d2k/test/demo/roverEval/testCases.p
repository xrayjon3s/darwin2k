int numTestCases = 4;
int failOnCollision = 0;
double maxCaseTime = 20;
double maxRoll = 50;
double maxPitch = 50;
double maxXerror = 3.0;

double initPosX = 0;
double initPosY = 7.7;
double initPosZ = 0;
double initQR = 1;
double initQI = 0;
double initQJ = 0;
double initQK = 0;

double groundMuS = 0.7;
double groundMuD = 0.6;
double rockMuS = 2.0;
double rockMuD = 2.0;
double terrainSizeX = 10;
double terrainSizeY = 20;
double terrainOriginX = -5;
double terrainOriginY = 0;
double terrainOriginZ = 0;

double goalY = 14;
double driveSpeed = 0.55;  /* 0.55 = 2km/hr */
double driveAcc = 2.0;
int useRearForCompletion = 0;
int obsType = 0;

double stressCheckInterval = 0.01;

double stepStart = 8.0;

char soilMaterial[80] = "soilMaterial";
char rockMaterial[80] = "rockMaterial";

/***********************************************************************
 *
 * test 0 - positive, infinite obstacle
 *
 **********************************************************************/
#testCase0
int enabled = 1;
char testFunc[200] = "stepTest";
double stepHeight = 0.1;
double stepLength = -1; 
int useFullWidth = 1;
int obsType = 0;
char activeMetrics[80] = "1 5 6 7 11";
double goalY = 8.0;
int useRearForCompletion = 1;
double maxCaseTime = 11;
double groundMuS = 0.9;
double groundMuD = 0.8;

/***********************************************************************
 *
 * test 1 - positive, discrete obstacle, full-width
 *
 **********************************************************************/
#testCase1
int enabled = 1;
char testFunc[200] = "stepTest";
double stepHeight = 0.3;
double stepLength = 0.1;
int useFullWidth = 0;
int obsType = 1;
double rockMuS = 1.0;
double rockMuD = 0.9;
char activeMetrics[80] = "1 5 6 7 11";
double goalY = 9.0;
int useRearForCompletion = 1;
double maxCaseTime = 14.0;

/**********************************************************************
 *
 * 20 degree slope for sizing actuators.  Note that view doesn't
 * align to gravity automatically
 *
 **********************************************************************/
#testCase2
char testFunc[200] = "slopeTest";
double slope = 20;
double slopeHeading = 0;
double goalY = 9.7;
int failOnCollision = 0;
double groundMuD = 1.0;
double groundMuS = 1.0;
double driveAcc = 2.0;
char activeMetrics[80] = "4";
double maxCaseTime = 5.0;

#testCase3
char testFunc[200] = "fromFile";
char terrainFile[80] = "randTerrain";
double initPosX = 0;
double initPosY = 1.5;
double initPosZ = 0.2;    
double initR = 1;
double initI = 0;
double initJ = 0;
double initK = 0;

#soilMaterial
enum materialType {ROCK, SOIL, SNOW} = SOIL;
double grainSize = 1e-3;
double bulkDensity = 1500;
double cohesion = 2.0;
double internalFriction = 20.0;
double gravity = 9.8;
double Nc = 13.0;
double Nq = 6.5;
double Ng = 3.0;

#rockMaterial
enum materialType {ROCK, SOIL, SNOW} = ROCK;
