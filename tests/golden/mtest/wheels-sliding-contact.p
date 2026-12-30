int useDisplay = 0;
int whichTest = 6;
double endTime = 2.0;
double dt = 0.03;
int useFeatherstone = 0;
int useFeatherstoneConstraints = 0;
int freeBase = 2;
int armLength = 3;
int addJointLimits = 1;
int computeConnectionForces = 0;
int fudgeInertials = 0;
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -9.8;
double viscousFriction = 0.02;
double dryFriction = 0.02;
double inertia = 0.1;
int readObstacles = 1;
char obstacleFilename[80] = "plane.dat";
int useRolling = 0;
double initPosZ = 0.25;
double initPosX = 0.0;
double initPosY = 0.0;
double initQR = 0.7071067811865476;
double initQI = 0.7071067811865476;
double initQJ = 0.0;
double initQK = 0.0;

#dynamicSystem
int verboseLevel = 0;
char solverContext[80] = "rungeKutta4";

#rungeKutta4
int verboseLevel = 1;
double tol = 1e-4;
