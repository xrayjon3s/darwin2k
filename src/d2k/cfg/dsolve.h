//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
// CVS ID:
//   $Id: dsolve.h,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: dsolve.h,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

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

extern int dlpxcount; // from donlp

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
  int updateDInfo(void);

  int computeForces(ptrList *bconstraints,
		    ptrList *uconstraints,
		    const vector &TmV,
		    int &appliedImpulse);

  // returns 1 if the state needs to be sync'd w/ donlp, 0 o/w
  int needsStateUpdate(void) {
    return (dlpxcount != lastCount);
  }
  
  // updates f, a, and thetaDotDot based on F
  void updateState(double *F);

  // call the main donlp optimization function
  int doDonlp(void);
};

int computeConstraintsDonlp2(donlpSolver *dlps);

#endif /* INCdsolve_h */
