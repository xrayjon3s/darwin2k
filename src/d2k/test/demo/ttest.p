char evalType[80] = "evaluator";

/**********************************************************************/
/* ttest-specific stuff                                               */
/**********************************************************************/
int addTetherConstraint = 0;
double bodyPtX = 0.0;
double bodyPtY = 0.1;
double bodyPtZ = 0.0;
double anchorPtX = 0.0;
double anchorPtY = 0.0;
double anchorPtZ = 4.0;
int linkIndex = -1;
int chainIndex = 0;
int lockRevoluteJoints = 0;
int useTetherImpulses = 0;

/**********************************************************************/
/* misc globals                                                       */
/**********************************************************************/
int lowDetailTubeNumSides = 16;
int addJointLimitConstraints = 1;
int addStaticJointFriction = 0;
int addDynamicJointFriction = 1;
int constraintUseCorrections = 1;

int componentVerboseLevel = 1;
int constraintVerboseLevel = 1;
int dynamicVerboseLevel = 1;
int svdVerboseLevel = 1;

double displayDt = 0.03; /* was 0.03 */

/*
double initR = 0.7071;
double initI = 0.7071;
double initJ = 0.0;
double initK = 0.0;
*/
double initX = 2.0;
double initY = 2.0;
double initZ = 0.0;

#synGLDisplay
int useLowDetail = 1;
int drawWorldAxes = 1;
int smoothShading = 1; 
int verboseLevel = 2;
double eyePosX = 4.0;
double eyePosY = 1.0;
double eyePosZ = 2.0;
double lookAtX = 0.0;
double lookAtY = 0.0;
double lookAtZ = -1.0;
double vupX = 0.0;
double vupY = 0.0;
double vupZ = 1.0;
double fov = 70.0;
int xsize = 600;
int ysize = 800;


#evaluator  
int verboseLevel = 1;
int numComponents = 1;
double maxRealtime = 120.0;
double simTimeout = 90.0;  
int startPaused = 1;
double dt = 0.03;
int newEvComponentSpec = 1;
int numTaskParams = 0;

#evComponent0
int verboseLevel = 1;
int enabled = 1;
char class[80] = "rungeKutta4";
char label[80] = "dynamicSolver";
double maxDt = 0.03;
double minDt = 0.0001;
double tol = 1e-5;
int maxSteps = 500;
int useDynamics = 1;
/*char controllerLabel[80] = "controller";*/

