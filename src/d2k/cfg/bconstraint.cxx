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
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>    
#pragma hdrstop

#include <svd.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>

#define DO_CHECKS 1

DEFINE_CLASS_ID(bconstraint); 
DEFINE_CLASS_ID(rigidClosure);

#if 0
int bconstraint::computeJacobian(void) {
  if (!jdirty) return 1;

  resizeJacobian();
  if (!cfg->Mc) {
    if (verboseLevel >= SO_ERRORS) {
      logError("bconstraint::computeJacobian");
      logPrintf("configuration's Mc matrix has not been allocated.\n");
    }
    return 0;
  }

  // copy elements from Mc into JcT
  // this constraint's entries begin at column findex,
  // and there are dim() columns.  JcT computes how the constraint forces
  // map to *all* degrees of freedom, so all rows of Mc are used
  int d = dim();
  const double *p1 = cfg->Mc->addr(0, findex);
  double *p2 = JcT.elem();
  for (int i = 0; i < d; i++, p1 += cfg->constraintDOFs, p2 += d) {
    bcopy(p1, p2, d*sizeof(float));
  }

  return 1;
}
#endif
 
rigidClosure::rigidClosure(configuration *Cfg,
			   svTriple *VcDot1, svTriple *VcDot2,
			   svTriple *OmegaDot1, svTriple *OmegaDot2) {
  vDiff = omegaDiff = NULL;
  init(Cfg, VcDot1, VcDot2, OmegaDot1, OmegaDot2);
}

rigidClosure::rigidClosure(configuration *Cfg,
			   svTriple *VcDot1, 
			   svTriple *OmegaDot1) { 
  vDiff = omegaDiff = NULL;
  init(Cfg, VcDot1, NULL, OmegaDot1, NULL);
}

rigidClosure::~rigidClosure(void) {
  deleteConstraintEquations();

  vDiff->unref();
  omegaDiff->unref();
}

int rigidClosure::init(configuration *Cfg,
		       svTriple *VcDot1, svTriple *VcDot2,
		       svTriple *OmegaDot1, svTriple *OmegaDot2) {
  cfg = Cfg;
  vcDot1 = VcDot1;
  vcDot2 = VcDot2;
  omegaDot1 = OmegaDot1;
  omegaDot2 = OmegaDot2;
  
  findex = -1;
  resizeJacobian();

#if DO_CHECKS
  if (vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::init");
      logPrintf("svals have already been allocated.\n");
    }
    return 0;
  }
#endif

  vDiff = new svTripleResult(cfg->numDOFs+1);
  omegaDiff = new svTripleResult(cfg->numDOFs+1);

  vDiff->ref();
  omegaDiff->ref();

  vDiff->name = "vDiff";
  omegaDiff->name = "omegaDiff";
  
  return 1;
}

int rigidClosure::createConstraintEquations(void) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::createConstraintEquations");
      logPrintf("svals have not been allocated.\n");
    }
    return 0;
  }
#endif

  if (vcDot2) {
    *vDiff = *vcDot1 - *vcDot2;
  } else {
    *vDiff = *vcDot1;
  }
  
  if (omegaDot2) {
    *omegaDiff = *omegaDot1 - *omegaDot2;
  } else {
    *omegaDiff = *omegaDot1;
  }
  
  return 1;
}

int rigidClosure::deleteConstraintEquations(void) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::deleteConstraintEquations");
      logPrintf("no constraint equations to delete.\n");
    }
    return 0;
  }
#endif

  vDiff->removeAll();
  omegaDiff->removeAll();

  return 1;
}

void rigidClosure::print(int printVal) {
  logPrintf("%s: ", className());
  if (vDiff) vDiff->print(printVal);
  logPrintf("%s: ", className());
  if (omegaDiff) omegaDiff->print(printVal);
  if (cfg->accFCmd && vDiff) vDiff->printCollapsed(*cfg->accFCmd);
  if (cfg->accFCmd && omegaDiff) omegaDiff->printCollapsed(*cfg->accFCmd);
}

int rigidClosure::resize(int newSize) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::resize");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("resize: %d -> %d\n", vDiff->n, newSize);
  }

  newSize += 1;
  vDiff->resize(newSize); 
  omegaDiff->resize(newSize);
  resizeJacobian();

  return 1;
}

int rigidClosure::setDirtyFlags(void) { 
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::setDirtyFlags");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  vDiff->setDirtyFlag();
  omegaDiff->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int rigidClosure::updateFlags(void) {
  int retval = 1;
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::updateFlags");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif
  if (vDiff->dirty) retval &= vDiff->updateFlags();
  if (omegaDiff->dirty) retval &= omegaDiff->updateFlags();

  return retval;
}

int rigidClosure::eval(int onlyConst) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::eval");
      logPrintf("svals have not been allocatd.\n");
    }
    return 0;
  }
#endif

  vDiff->eval(onlyConst);
  omegaDiff->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  Cdot = (*cfg->vel)*JcT; 

  return 1;
}

const double *rigidClosure::getCoefficients(int whichDof) const {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::eval");
      logPrintf("svals have not been allocatd.\n");
    }
    return 0;
  }
#endif

  if (whichDof >= 0 && whichDof < 3) {
    return vDiff->v[whichDof];
  } else if (whichDof >= 3 && whichDof < 6) {
    return omegaDiff->v[whichDof-3];
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::getCoefficients");
      logPrintf("bad equation index %d (should be >= 0 and <= 5)\n",
		whichDof);
    }
    return NULL;
  }
}

