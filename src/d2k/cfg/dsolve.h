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

class donlpSolver : public constraintSolver {
public:
  MAKE_COVER_FUNCTIONS(donlpSolver);
  DECLARE_PARENT_CLASS(constraintSolver);

  vector Atb;
  matrix AtA,            // transpose(A)*A
    O;                   // objective matrix
  int ni;                // number of inequality constraint dimensions
  int ne;                // number of equality constraint dimensions

  donlpSolver(void) : constraintSolver() { 
  }
  donlpSolver(configuration *Cfg) : constraintSolver(Cfg) {
  }

  int composeMatrices(const vector &TmV);  
  int computeForces(ptrList *bconstraints,
		    ptrList *uconstraints,
		    const vector &TmV,
		    int &appliedImpulse);
  constraint *getConstraint(int i) {
    return (constraint *)(constraints.list[i]);
  }
  int numConstraints(void) { return constraints.n; }

  double donlpSolver::computeO(void);
  int doDonlp(void);
};

int computeConstraintsDonlp2(donlpSolver *dlps);

#endif /* INCdsolve_h */
