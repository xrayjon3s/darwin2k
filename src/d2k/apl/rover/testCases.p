
int numTestCases = 5;
double maxTotalTime = 50;
double maxCaseTime = 4.0;
double maxRoll = 50;
double maxPitch = 50;
double maxXerror = 0.5;

double initPosX = 0;
double initPosY = 7;
double initPosZ = 0.0;
double initQR = 1;
double initQI = 0;
double initQJ = 0;
double initQK = 0;

double groundMuS = 0.9;
double groundMuD = 0.7;
double rockMuS = 0.9;
double rockMuD = 0.7;
double terrainSizeX = 10;
double terrainSizeY = 20;
double terrainOriginX = -5;
double terrainOriginY = 0;
double terrainOriginZ = 0;

double goalY = 15.0;
double driveSpeed = 0.5; 
double driveAcc = 1.0;

double stressCheckInterval = 0.01;

#testCase0
int enabled = 0;
char testFunc[200] = "slopeTest";
double slope = 0;
double slopeHeading = 0;
double eyePosX = 10.0;
double eyePosY = 8.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 8.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double maxCaseTime = 10.0;
double goalY = 18;

#testCase1
int enabled = 1;
char testFunc[200] = "stepTest";
double stepStart = 8;
double stepHeight = -0.15;
double stepLength = 1.5;
int useFullWidth = 1;
int obsType = 0;
int addSlope = 0;
double slope = 10;
double slopeHeading = 0;
double maxCaseTime = 15.0;
double stressCheckInterval = 0.01;
int recordFrames = 0;
char animBaseName[80] = "/home/cleger/movie/movie";


#testCase2
int enabled = 1;
char testFunc[200] = "stepTest";
double stepStart = 8;
double stepHeight = 0.15;
double stepLength = 1.5;
int useFullWidth = 1;
int obsType = 0;

#testCase3
int enabled = 0;
char testFunc[200] = "slopeTest";
double slope = 15;
double slopeHeading = 0;
double eyePosX = 10.0;
double eyePosY = 8.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 8.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.259;
double vupZ = 0.966;
double maxCaseTime = 15.0;

#testCase4
int enabled = 1;
char testFunc[200] = "slopeTest";
double slope = 30;
double slopeHeading = 0;
double eyePosX = 10.0;
double eyePosY = 8.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 8.0;
double lookAtZ = 0.0;
double vupX = 0.0;
double vupY = 0.5;
double vupZ = 0.866;
double maxCaseTime = 15.0;
double goalY = 12;

#testCase5
int enabled = 0;
char testFunc[200] = "distributionTest";
int addSlope = 0;
double slope = 0;
double slopeHeading = 0;
double maxCaseTime = 20.0;
double initPosX = 0;
double initPosY = 5;
double initPosZ = 0.5;
double minRockDimeter = 0.05;
double maxRockDiameter = 0.5;
enum distType { COVERAGE_10, COVERAGE_20, COVERAGE_30, COVERAGE_40 } = COVERAGE_10; 

