#ifndef INCdsolve_h
#define INCdsolve_h

//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// donlpSolver
//////////////////////////////////////////////////////////////////////

extern int dlpxCount; // from donlp

class donlpSolver : public constraintSolver {
public:
  MAKE_COVER_FUNCTIONS(donlpSolver);
  DECLARE_PARENT_CLASS(constraintSolver);

  matrix Ad,             // A w/o cols for dynamic friction force components
    Fd;                  // maps dlpf to f
  int ni;                // number of inequality constraint dimensions
  int ne;                // number of equality constraint dimensions
  int nf;                // number of force components for donlp
  vector thetaDotDot;    // cached joint (not constraint) accelerations
  vector dlpf;           // donlp2 force vector - no dyn. fric. components
  int lastCount;         
  constraint **constraintFromHIndex;  // maps index to constraint
  constraint **constraintFromGIndex;  // maps index to constraint

  donlpSolver(void) : constraintSolver() { 
    lastCount = -1;
    constraintFromHIndex = constraintFromGIndex = NULL;
    ni = ne = nf = 0;
  }
  donlpSolver(configuration *Cfg) : constraintSolver(Cfg) {
    constraintFromHIndex = constraintFromGIndex = NULL;
    ni = ne = nf = 0;
    lastCount = -1;
  }
  ~donlpSolver(void);

  int composeMatrices(const vector &TmV);  

  int computeForces(ptrList *bconstraints,
		    ptrList *uconstraints,
		    const vector &TmV,
		    int &appliedImpulse);

  // returns 1 if the state needs to be sync'd w/ donlp, 0 o/w
  int needsStateUpdate(void) {
    return (dlpxCount != lastCount);
  }
  
  // updates f, a, and thetaDotDot based on F
  void updateState(double *F);

  // call the main donlp optimization function
  int doDonlp(void);
};

int computeConstraintsDonlp2(donlpSolver *dlps);

#endif /* INCdsolve_h */
