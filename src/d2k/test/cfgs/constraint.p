char evalType[80] = "evaluator";
double initZ = 0.1;
double displayDt = 0.03;
int recordFrames = 0;
int addRigidConstraint = 0;
int addJointConstraints = 1;
char animBaseName[80] = "/user/blah/hopperAnim";
int constraintVerboseLevel = 1;
int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;

#evaluator  
int numComponents = 2;
int PElowDetailDisplay = 1;
int PEdisplayPoints = 0;
int PEdisplayPaths = 0;
int PEshowWorldAxes = 0;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int recordFrames = 0;
char animBaseName[80] = "/user/blah/hopperAnim";
int verboseLevel = 2;
int newEvComponentSpec = 1;
int cfgDynamicVerboseLevel = 1;
int lowDetailTubeNumSides = 12;
int preventInitialPose = 0;
int numTaskParams = 0;

#evComponent0
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.01;
double tol = 1e-5;
int maxSteps = 100;
int useDynamics = 1;
int verboseLevel = 1;

#evComponent1
int enabled = 0;
char class[80] = "pidController";
double kp = 10;
double kd = 0;

