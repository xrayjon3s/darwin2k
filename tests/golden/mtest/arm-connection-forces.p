int useDisplay = 0;
int whichTest = 5;
double endTime = 2.0;
double dt = 0.03;
int useFeatherstone = 0;
int useFeatherstoneConstraints = 0;
int freeBase = 0;
int armLength = 3;
int addJointLimits = 1;
int computeConnectionForces = 1;
int fudgeInertials = 0;
double gravityX = 0.0;
double gravityY = 0.0;
double gravityZ = -9.8;
double viscousFriction = 0.02;
double dryFriction = 0.02;
double inertia = 0.1;

#dynamicSystem
int verboseLevel = 0;
char solverContext[80] = "rungeKutta4";

#rungeKutta4
int verboseLevel = 1;
double tol = 1e-4;
