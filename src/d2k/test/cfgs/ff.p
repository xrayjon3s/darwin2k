/***********************************************************************/ 
#ffController
char label[80] = "ffController";
double maxDt = 0.03;
double mu = 0.1;
double lambda0 = 0.01;
double minRate = 0.0001;


/***********************************************************************/ 
#relativePath
char label[80] = "relativePath";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 3;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 0;
double tol = 0.002; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 1.0;
double maxAcc = 4.0;
double omega = (1.0*M_PI);
double maxOmegaDot = (4.0*M_PI);
char pathFilename[80] = "ffPath";

/***********************************************************************/ 
#basePath
int enabled = 0;
char label[80] = "basePath";

double M_PI = 3.1415;
double TO_RAD = 0.017453293;

int np = 1;
int endPtNum = 0;
int pathNum = 0;
int usePayload = 1;
double tol = 0.002; 
double vTol = 0.01;
double angleTol = (3.0*TO_RAD);
double vel = 0.03;
double maxAcc = 0.1;
double omega = (0.1*M_PI);
double maxOmegaDot = (0.2*M_PI);
char pathFilename[80] = "ffBasePath";

