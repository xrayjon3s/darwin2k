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
// $Id: constraint.cxx,v 1.79 2003/02/12 01:04:41 xrayjones Exp $
//
// Change History:
//   $Log: constraint.cxx,v $
//   Revision 1.79  2003/02/12 01:04:41  xrayjones
//   Added dependent include files
//
//   Revision 1.78  2002/03/29 01:56:07  xrayjones
//   Misc constraint stuff
//
//   Revision 1.77  2002/03/20 16:49:33  xrayjones
//   Bug fixes
//
//   Revision 1.76  2002/03/19 16:59:00  xrayjones
//   Fixing rigidClosure bugs
//
//   Revision 1.75  2002/03/19 05:32:43  xrayjones
//   misc changes
//
//   Revision 1.74  2002/03/17 05:12:15  xrayjones
//   Fixed bugs
//
//   Revision 1.73  2002/03/17 00:02:34  xrayjones
//   Fixed memory bugs
//
//   Revision 1.72  2002/03/14 17:14:09  xrayjones
//   Misc stuff
//
//   Revision 1.71  2002/03/08 03:17:15  xrayjones
//   Featherstone stuff
//
//   Revision 1.70  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.69  2002/02/28 02:06:22  xrayjones
//   Featherstone fixes
//
//   Revision 1.68  2002/02/27 16:51:37  xrayjones
//   Adding jacobian stuff
//
//   Revision 1.67  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.66  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.65  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
//   Revision 1.64  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.63  2002/01/28 06:24:11  xrayjones
//   More fixes for free-flyer demo
//
//   Revision 1.62  2002/01/27 20:20:43  xrayjones
//   Trying to get LAPACK SVD working
//
//   Revision 1.61  2002/01/26 21:56:45  xrayjones
//   Fixed bug revealed by hex demo
//
//   Revision 1.60  2002/01/25 23:27:23  xrayjones
//   Misc changes
//
//   Revision 1.59  2002/01/25 20:05:49  xrayjones
//   contact stuff
//
//   Revision 1.58  2001/12/05 16:15:21  xrayjones
//   Adding Log tag
//
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

#include <svd.h>
#include <dynoConstraint.h>

DEFINE_CLASS_ID(constraint);
DEFINE_CLASS_ID(bconstraint);
DEFINE_CLASS_ID(uconstraint);
DEFINE_CLASS_ID(limitConstraint);
DEFINE_CLASS_ID(jointStictionConstraint);
DEFINE_CLASS_ID(simpleJointConstraint);
DEFINE_CLASS_ID(contactConstraint);
DEFINE_CLASS_ID(rigidClosure);
DEFINE_CLASS_ID(ballJointConstraint);
DEFINE_CLASS_ID(planarPinConstraint);
DEFINE_CLASS_ID(frictionContact);
DEFINE_CLASS_ID(rollingContact);

//////////////////////////////////////////////////////////////////////
//
// general constraint stuff
//
//////////////////////////////////////////////////////////////////////

constraint::constraint(void) {
  mech = NULL;
  findex = -1;
  cDotTol = CDOT_TOL;
  _hasPosLimit = NULL;
  maxForce = NULL;
  minForce = NULL;
  active = 1;
  kv = 0;
  kp = 10;
  otherMechs = NULL;
  inSystem = 0;
  frec = NULL;
  objType = dynamicSystem::CONSTRAINT;
}

constraint::~constraint(void) {
  if (otherMechs) delete otherMechs;
  if (_hasPosLimit) delete[] _hasPosLimit;
  if (maxForce) delete[] maxForce;

  while (frec) {
    linkForceRecord *next = frec->next;
    delete frec;
    frec = next;
  }
}

//////////////////////////////////////////////////////////////////////
// int constraint::computeJacobian(void)
//   computes the jacobian matrix Jc for the constraint from the
//   constraint s-val equations
//////////////////////////////////////////////////////////////////////
int constraint::computeJacobian(void) {
  if (jdirty) {
    for (int i = 0; i < dim(); i++) {
      Jc.setRow(i, getCoefficients(i) + 1);
    }
  }
  jdirty = 0;
  return 1;
}

int constraint::getGeneralizedForce(vector &gf) {
  if (gf.size() != dim()) gf.resize(dim());

  if (!active) {
    logWarning("constraint::getGeneralizedForce");
    logPrintf("  constraint is not active\n");
    gf = 0;
    return 0;
  }

  mechanism *m = mech;
  if (!mech) {
    logWarning("constraint::getGeneralizedForce");
    logPrintf("  no mechanism!\n");
    gf = 0;
    return 0;
  }
  if (m->parent) m = m->parent;

  m->cs->f.getSlice(findex, gf);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraint::addToSystem(void)
//
//////////////////////////////////////////////////////////////////////
int constraint::addToSystem(void) {
  int i;

#if 0
  logPrintf("*** adding constraint %s (%p) to system ***\n",
	    className(), this);
#endif

  if (!mech) {
    logError("constraint::addToSystem");
    logPrintf("  %s constraint's mech is NULL\n", className());
    return 0;
  }

  if (mech->ds) {
    mech->myConstraints->push_back(this);
    if (otherMechs) {
      for (i = 0; i < isize(*otherMechs); i++) {
        mechanism *om = (*otherMechs)[i];
        if (!om->ds) {
          logError("constraint::addToSystem");
          logPrintf("  mechanism has not been added to a dynamicSystem\n");
          logPrintf("  make sure all mechanisms are added to the\n");
          logPrintf("  dynamic system before creating constraints that\n");
          logPrintf("  reference them.\n");
          return 0;
        }
        om->myConstraints->push_back(this);
      }
    }
    if (!mech->ds->addConstraintInternal(this)) {
      logError("constraint::addToSystem");
      logPrintf("  dynamicSystem::addConstraint failed for %s\n", className());
      return 0;
    }
  } else {
    logError("constraint::addToSystem");
    logPrintf("  mechanism doesn't have an associated dynamicSystem\n");
    logPrintf("  dynamicSystem::addMechanism() must be called\n");
    logPrintf("  before creating a constraint on a mechanism\n");
    return 0;
  }

  inSystem = 1;

  for (i = 0; i < isize(links); i++) {
    link *l = links[i];
    l->constraints.push_back(this);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraint::removeFromSystem(void)
//
//////////////////////////////////////////////////////////////////////
int constraint::removeFromSystem(void) {
  int i, j;

#if 0
  logPrintf("*** removing constraint %s (%p, idx = %d) from system ***\n",
	    className(), this, findex);
#endif

  if (!inSystem) {
    logWarning("constraint::removeFromSystem");
    logPrintf("  constraint %p (%s) is not in a system\n", this, className());
    logPrintf("  ---deactivating---\n");
    active = 0;
    return 0;
  }
  inSystem = 0;
  if (!mech) {
    logError("constraint::removeFromSystem");
    logPrintf("  %s constraint's mech is NULL\n", className());
    return 0;
  }

  if (mech->ds) {
    if (!mech->ds->removeConstraintInternal(this)) {
      logError("constraint::removeFromSystem");
      logPrintf("  dynamicSystem::addConstraint failed for %s\n", className());
      return 0;
    }
    if (removeValue(*mech->myConstraints, this) < 0) {
      logError("contraint::removeFromSystem");
      logPrintf("  [1] constraint %p was not in mech %p's myConstraints\n",
                this, mech);
      return 0;
    }
    if (otherMechs) {
      for (i = 0; i < isize(*otherMechs); i++) {
        mechanism *otherMech = (*otherMechs)[i];
        if (removeValue(*otherMech->myConstraints, this) < 0) {
          logError("contraint::removeFromSystem");
          logPrintf("  [2] constraint %p was not in mech %p's myConstraints\n",
                    this, otherMech);
          return 0;
        }
      }
    }
  } else {
    logError("constraint::removeFromSystem");
    logPrintf("  mechanism doesn't have an associated dynamicSystem\n");
    logPrintf("  dynamicSystem::addMechanism() must be called\n");
    logPrintf("  before creating a constraint on a mechanism\n");
    return 0;
  }
  ds = NULL;

  for (i = 0; i < isize(links); i++) {
    link *l = links[i];
    for (j = 0; j < isize(l->constraints); j++) {
      if (l->constraints[j] == this) {
        removeAt(l->constraints, j);
        j--;
      }
    }
  }

  return 1;
}

int constraint::applyToMech(mechanism *m, int subtract) {
  const linkForceRecord *rec;
  int retval = -1;

  for (rec = getForces(); rec; rec = rec->next) {
    if (rec->l->mech == m) {
      retval = 1;
      if (subtract == -1) {
        rec->l->addForce(-rec->f, -rec->n, rec->pt, rec->p);
      } else {
        rec->l->addForce(rec->f, rec->n, rec->pt, rec->p);
      }
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
// rigidClosure methods
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// rigidClosure
//
//////////////////////////////////////////////////////////////////////
rigidClosure::rigidClosure(link *L1, link *L2, part *P1, part *P2) {
  l1 = L1;
  l2 = L2;
  p1 = P1;
  p2 = P2;
  kp = 100;
  kv = 80;
  C.resize(6);
  Cdot.resize(6);
  distTol = 5e-3;

  init();

  bodyPt1 = l1->Tinv(l2->x);

#if 1
  logPrintf("-----rigidClosure-----\n");
  PRINT_TRIPLE(l1->x);
  PRINT_TRIPLE(l2->x);
  PRINT_TRIPLE(bodyPt1);
  PRINT_TRIPLE(l1->T(bodyPt1));
#endif

  C = 0;
  Cdot = 0;
}

//////////////////////////////////////////////////////////////////////
//
// rigidClosure
//
//////////////////////////////////////////////////////////////////////
rigidClosure::rigidClosure(link *L1, part *P) {
  l1 = L1;
  l2 = NULL;
  p1 = P;
  p2 = NULL;
  kp = 100;
  kv = 80;
  init();
  distTol = 5e-3;

  C.resize(6);
  Cdot.resize(6);

  C = 0;
  Cdot = 0;
}

//////////////////////////////////////////////////////////////////////
//
// ~rigidClosure
//
//////////////////////////////////////////////////////////////////////
rigidClosure::~rigidClosure(void) {
  // deleteConstraintEquations();
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::init(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::init(void) {
  mech = l1->mech;

  if (l2 && l2->mech != l1->mech) {
    otherMechs = new std::vector<mechanism *>;
    otherMechs->push_back(l2->mech);
  }
  if (!l2) {
    bodyPt1 = l1->x;
    q1 = l1->Q;
  }

  links.push_back(l1);
  if (l2) links.push_back(l2);

  findex = -1;
  resizeJacobian();

  vDotDiff = NULL;
  omegaDotDiff = NULL;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::createConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::createConstraintEquations(void) {
  if (vDotDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::init");
      logPrintf("svals have already been allocated.\n");
    }
    return 0;
  }

  vDotDiff = new svTripleResult(mech->systemDOFs + 1);
  omegaDotDiff = new svTripleResult(mech->systemDOFs + 1);

  vDotDiff->ref();
  omegaDotDiff->ref();

  vDotDiff->name = "vDotDiff";
  omegaDotDiff->name = "omegaDotDiff";

  if (l2) {
    *vDotDiff = *l1->vcDotS + vDotTerms;
    *vDotDiff += (*l1->omegaDotS ^ v1);
    *vDotDiff -= *l2->vcDotS;
  } else {
    // the constraint eqn is simply vDot1 = 0
    *vDotDiff = *l1->vcDotS;
  }

  if (l2) {
    *omegaDotDiff = *l1->omegaDotS - *l2->omegaDotS;

    // similar to above
  } else {
    // likewise
    *omegaDotDiff = *l1->omegaDotS;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::setDynamicValues(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::setDynamicValues(void) {
  C = 0;
  Cdot = 0;

  if (l2) {
    triple pt(l1->T(bodyPt1));

    v1 = pt - l1->x;
    vDotTerms = l1->omega ^ (l1->omega ^ v1);

    triple Ctemp = pt;
    pt = l2->x;
    Ctemp -= pt;
    C(0) = Ctemp(0);
    C(1) = Ctemp(1);
    C(2) = Ctemp(2);

    PRINT_TRIPLE(l1->omega);
    PRINT_TRIPLE(l1->Tdot(bodyPt1));
    PRINT_TRIPLE(l1->v);
    PRINT_TRIPLE(l2->v);
    Ctemp = l1->Tdot(bodyPt1) - l2->v;
    PRINT_TRIPLE(Ctemp);
    Cdot(0) = Ctemp(0);
    Cdot(1) = Ctemp(1);
    Cdot(2) = Ctemp(2);

    Ctemp = l1->omega - l2->omega;
    Cdot(3) = Ctemp(0);
    Cdot(4) = Ctemp(1);
    Cdot(5) = Ctemp(2);
  } else {
    triple diff = l1->x - bodyPt1;
    C(0) = diff(0);
    C(1) = diff(1);
    C(2) = diff(2);

    triple omega = computeOmega(q1, l1->Q, 1);
    C(3) = omega(0);
    C(4) = omega(1);
    C(5) = omega(2);

    Cdot(0) = l1->v(0);
    Cdot(1) = l1->v(1);
    Cdot(2) = l1->v(2);

    Cdot(3) = l1->omega(0);
    Cdot(4) = l1->omega(1);
    Cdot(5) = l1->omega(2);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::eval(int onlyConst)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::eval(int onlyConst) {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("rigidClosure::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  vDotDiff->eval(onlyConst);
  omegaDotDiff->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::deleteConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::deleteConstraintEquations(void) {
  if (vDotDiff) vDotDiff->unref();
  if (omegaDotDiff) omegaDotDiff->unref();

  vDotDiff = NULL;
  omegaDotDiff = NULL;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void rigidClosure::print(int printVal)
//
//////////////////////////////////////////////////////////////////////
void rigidClosure::print(int printVal) {
  logPrintf("%s: ", className());
  if (vDotDiff && !vDotDiff->dirty) vDotDiff->print(printVal);
  logPrintf("%s: ", className());
  if (omegaDotDiff && !omegaDotDiff->dirty) omegaDotDiff->print(printVal);
  if (mech->systemAcc && vDotDiff && !vDotDiff->dirty) {
    vDotDiff->printCollapsed(*mech->systemAcc);
  }
  if (mech->systemAcc && omegaDotDiff && !omegaDotDiff->dirty) {
    omegaDotDiff->printCollapsed(*mech->systemAcc);
  }

  triple omegaDot1 = l1->omegaDotS->collapse(*mech->systemAcc);
  triple vcDot1 = l1->vcDotS->collapse(*mech->systemAcc);
  PRINT_TRIPLE(vcDot1);
  PRINT_TRIPLE(omegaDot1);
  PRINT_TRIPLE(l1->omega);
  if (l2) {
    triple omegaDot2 = l1->omegaDotS->collapse(*mech->systemAcc);
    triple vcDot2 = l2->vcDotS->collapse(*mech->systemAcc);
    PRINT_TRIPLE(vcDot2);
    PRINT_TRIPLE(omegaDot2);

    triple accDiff = vcDot1 + (omegaDot1 ^ v1) - vcDot2 + vDotTerms;
    PRINT_TRIPLE(v1);
    PRINT_TRIPLE(l2->x);
    PRINT_TRIPLE(l1->T(bodyPt1));
    PRINT_TRIPLE(omegaDot1 ^ v1);
    PRINT_TRIPLE(l1->omega ^ (l1->omega ^ v1));
    PRINT_TRIPLE(vDotTerms);
    PRINT_TRIPLE(accDiff);
  }
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::resize(int newSize)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::resize(int newSize) {
#if DO_CHECKS
  if (!vDotDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::resize");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("resize: %d -> %d\n", vDotDiff->n, newSize);
  }

  newSize += 1;
  vDotDiff->resize(newSize);
  omegaDotDiff->resize(newSize);
  resizeJacobian();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::setDirtyFlags(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::setDirtyFlags(void) {
#if DO_CHECKS
  if (!vDotDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::setDirtyFlags");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  vDotDiff->setDirtyFlag();
  omegaDotDiff->setDirtyFlag();
  jdirty = 1;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::updateFlags(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::updateFlags(void) {
  int retval = 1;
#if DO_CHECKS
  if (!vDotDiff) {
    logError("rigidClosure::updateFlags");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif
  if (vDotDiff->dirty) retval &= vDotDiff->updateFlags();
  if (omegaDotDiff->dirty) retval &= omegaDotDiff->updateFlags();

  return retval;
}

int rigidClosure::computeLinkJacobian(link *L, matrix &J) {
  if (l2) {
    if (L == l2) {
      // constraint is defined about COM
      J = 0;
      J(0, 3) = -1;
      J(1, 4) = -1;
      J(2, 5) = -1;
      J(3, 0) = -1;
      J(4, 1) = -1;
      J(5, 2) = -1;
    } else {
      J = 0;

      // radial vector
      triple r(v1);

      J(0, 1) = r(2);
      J(0, 2) = -r(1);
      J(1, 0) = -r(2);
      J(1, 2) = r(0);
      J(2, 0) = r(1);
      J(2, 1) = -r(0);
      J(0, 3) = 1;
      J(1, 4) = 1;
      J(2, 5) = 1;
      J(3, 0) = 1;
      J(4, 1) = 1;
      J(5, 2) = 1;
    }
  } else {
    // constraint is defined about COM
    J = 0;
    J(0, 3) = 1;
    J(1, 4) = 1;
    J(2, 5) = 1;
    J(3, 0) = 1;
    J(4, 1) = 1;
    J(5, 2) = 1;
  }
  return 1;
}

int rigidClosure::computeLinkJacobianT(link *L, matrix &Jt) {
  if (l2) {
    if (L == l2) {
      Jt = 0;
      Jt(0, 0) = -1;
      Jt(1, 1) = -1;
      Jt(2, 2) = -1;
      Jt(3, 3) = -1;
      Jt(4, 4) = -1;
      Jt(5, 5) = -1;
    } else {
      // radial vector
      triple r(-v1);

      Jt = 1;
      Jt(3, 1) = r(2);
      Jt(3, 2) = -r(1);
      Jt(4, 0) = -r(2);
      Jt(4, 2) = r(0);
      Jt(5, 0) = r(1);
      Jt(5, 1) = -r(0);
    }
  } else {
    Jt = 1;
  }
  return 1;
}

int rigidClosure::addConstantAccelerations(double *b) {
  if (l2) {
    b[0] += vDotTerms(0);
    b[1] += vDotTerms(1);
    b[2] += vDotTerms(2);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// const double *rigidClosure::getCoefficients(int whichDof) const
//
//////////////////////////////////////////////////////////////////////
const double *rigidClosure::getCoefficients(int whichDof) const {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("rigidClosure::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  if (whichDof >= 0 && whichDof < 3) {
    return vDotDiff->v[whichDof];
  } else if (whichDof >= 3 && whichDof < 6) {
    return omegaDotDiff->v[whichDof - 3];
  } else {
    logError("rigidClosure::getCoefficients");
    logPrintf("bad equation index %d (should be >= 0 and <= 5)\n", whichDof);
    return NULL;
  }
}

//////////////////////////////////////////////////////////////////////
//
// int rigidClosure::violated(void)
//
//////////////////////////////////////////////////////////////////////
int rigidClosure::violated(void) {
  if (l2) {
    if (abs(l1->T(bodyPt1) - l2->x) > distTol) return -1;
  } else {
    if (abs(l1->x - bodyPt1) > distTol) return -1;
  }

  return 0;
}

const linkForceRecord *rigidClosure::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    if (l2) frec->next = new linkForceRecord;
  }
  vector v(6);

  getGeneralizedForce(v);

  frec->l = l1;
  frec->f(0) = v(0);
  frec->f(1) = v(1);
  frec->f(2) = v(2);
  frec->n(0) = v(3);
  frec->n(1) = v(4);
  frec->n(2) = v(5);
  frec->pt = l1->T(bodyPt1);
  frec->p = p1;

  if (l2) {
    linkForceRecord *frec2 = frec->next;
    frec2->l = l2;
    frec2->f(0) = -v(0);
    frec2->f(1) = -v(1);
    frec2->f(2) = -v(2);
    frec2->n(0) = -v(3);
    frec2->n(1) = -v(4);
    frec2->n(2) = -v(5);
    frec2->pt = l2->x;
    frec2->p = p2;
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
// ballJointConstraint methods
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// ballJointConstraint
//
//////////////////////////////////////////////////////////////////////
ballJointConstraint::ballJointConstraint(link *L1, const triple &BodyPt1,
                                         link *L2, const triple &BodyPt2,
                                         part *P1, part *P2) {
  l1 = L1;
  l2 = L2;
  p1 = P1;
  p2 = P2;
  bodyPt1 = BodyPt1;
  bodyPt2 = BodyPt2;

  init();
}

//////////////////////////////////////////////////////////////////////
//
// ballJointConstraint
//
//////////////////////////////////////////////////////////////////////
ballJointConstraint::ballJointConstraint(link *L1, const triple &BodyPt1,
                                         const triple &worldPt, part *P1) {
  l1 = L1;
  l2 = NULL;
  p1 = P1;
  p2 = NULL;
  bodyPt1 = BodyPt1;
  bodyPt2 = worldPt;

  init();
}

//////////////////////////////////////////////////////////////////////
//
// ~ballJointConstraint
//
//////////////////////////////////////////////////////////////////////
ballJointConstraint::~ballJointConstraint(void) {
  // deleteConstraintEquations();
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::init(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::init(void) {
  mech = l1->mech;

  links.push_back(l1);
  if (l2) links.push_back(l2);

  if (l2 && l2->mech != l1->mech) {
    otherMechs = new std::vector<mechanism *>;
    otherMechs->push_back(l2->mech);
  }

  findex = -1;
  resizeJacobian();

  vDotDiff = NULL;

  kp = 100;
  kv = 80;

  C.resize(3);
  Cdot.resize(3);

  C = 0;
  Cdot = 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::createConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::createConstraintEquations(void) {
  if (vDotDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("ballJointConstraint::init");
      logPrintf("svals have already been allocated.\n");
    }
    return 0;
  }

  vDotDiff = new svTripleResult(mech->systemDOFs + 1);
  vDotDiff->ref();
  vDotDiff->name = "vDotDiff";

  *vDotDiff = *l1->vcDotS + vDotTerms;
  *vDotDiff += (*l1->omegaDotS ^ v1);

  if (l2) {
    *vDotDiff -= *l2->vcDotS;
    *vDotDiff -= (*l2->omegaDotS ^ v2);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::setDynamicValues(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::setDynamicValues(void) {
  triple pt(l1->T(bodyPt1));

  v1 = pt - l1->x;
  vDotTerms = l1->omega ^ (l1->omega ^ v1);

  if (l2) {
    C = pt;
    pt = l2->T(bodyPt2);
    v2 = pt - l2->x;
    vDotTerms -= l2->omega ^ (l2->omega ^ v2);
    C -= pt;
    Cdot = l1->Tdot(bodyPt1) - l2->Tdot(bodyPt2);
  } else {
    C = pt - bodyPt2;
    Cdot = l1->Tdot(bodyPt1);
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("ballJointConstraint::setDynamicValues:\n");
    PRINT_TRIPLE(pt);
    PRINT_TRIPLE(v1);
    PRINT_TRIPLE(vDotTerms);
    PRINT_VECTOR(C);
    PRINT_VECTOR(Cdot);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::eval(int onlyConst)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::eval(int onlyConst) {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("ballJointConstraint::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  vDotDiff->eval(onlyConst);
  if (!onlyConst) computeJacobian();

  if (verboseLevel >= SO_DEBUG) {
    print(1);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::deleteConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::deleteConstraintEquations(void) {
  if (vDotDiff) vDotDiff->unref();
  vDotDiff = NULL;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void ballJointConstraint::print(int printVal)
//
//////////////////////////////////////////////////////////////////////
void ballJointConstraint::print(int printVal) {
  logPrintf("%s: ", className());
  if (vDotDiff && !vDotDiff->dirty) vDotDiff->print(printVal);
  logPrintf("%s: ", className());
  if (mech->systemAcc && vDotDiff && !vDotDiff->dirty) {
    vDotDiff->printCollapsed(*mech->systemAcc);
  }
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::resize(int newSize)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::resize(int newSize) {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("ballJointConstraint::resize");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("resize: %d -> %d\n", vDotDiff->n, newSize);
  }

  newSize += 1;
  vDotDiff->resize(newSize);
  resizeJacobian();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::setDirtyFlags(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::setDirtyFlags(void) {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("ballJointConstraint::setDirtyFlags");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif

  vDotDiff->setDirtyFlag();
  jdirty = 1;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::updateFlags(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::updateFlags(void) {
  int retval = 1;
#if DO_CHECKS
  if (!vDotDiff) {
    logError("ballJointConstraint::updateFlags");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif
  if (vDotDiff->dirty) retval &= vDotDiff->updateFlags();

  return retval;
}

int ballJointConstraint::computeLinkJacobian(link *l, matrix &J) {
  // FIXME
  return 1;
}

int ballJointConstraint::computeLinkJacobianT(link *l, matrix &Jt) {
  // FIXME
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// const double *ballJointConstraint::getCoefficients(int whichDof) const
//
//////////////////////////////////////////////////////////////////////
const double *ballJointConstraint::getCoefficients(int whichDof) const {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("ballJointConstraint::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  return vDotDiff->v[whichDof];
}

//////////////////////////////////////////////////////////////////////
//
// int ballJointConstraint::violated(void)
//
//////////////////////////////////////////////////////////////////////
int ballJointConstraint::violated(void) {
  if (l2) {
    if (abs(l1->T(bodyPt1) - l2->T(bodyPt2)) > 5e-3) return -1;
  } else {
    if (abs(l1->T(bodyPt1) - bodyPt2) > 5e-3) return -1;
  }
  return 0;
}

const linkForceRecord *ballJointConstraint::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    frec->next = new linkForceRecord;
  }

  if (!active) return frec;

  mechanism *m = mech;
  if (m->parent) m = m->parent;

  frec->n = 0;
  frec->f =
      triple(m->cs->f(findex), m->cs->f(findex + 1), m->cs->f(findex + 2));
  frec->l = l1;
  frec->pt = l1->T(bodyPt1);
  frec->n = 0;
  frec->p = p1;

  if (l2) {
    linkForceRecord *frec2 = frec->next;
    frec2->l = l2;
    frec2->f = frec->f;
    frec2->f.negate();
    frec2->pt = l2->T(bodyPt2);
    frec2->n = 0;
    frec2->p = p2;
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
// planarPinConstraint methods
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// planarPinConstraint
//
//////////////////////////////////////////////////////////////////////
planarPinConstraint::planarPinConstraint(link *L1, const triple &BodyPt1,
                                         link *L2, const triple &BodyPt2,
                                         const triple &nBody1, part *P1,
                                         part *P2) {
  l1 = L1;
  l2 = L2;
  p1 = P1;
  p2 = P2;
  bodyPt1 = BodyPt1;
  bodyPt2 = BodyPt2;
  n = nBody1;
  // verboseLevel = SO_DEBUG;

  init();
}

//////////////////////////////////////////////////////////////////////
//
// planarPinConstraint
//
//////////////////////////////////////////////////////////////////////
planarPinConstraint::planarPinConstraint(link *L1, const triple &BodyPt1,
                                         const triple &worldPt,
                                         const triple &nWorld, part *P1) {
  l1 = L1;
  l2 = NULL;
  p1 = P1;
  p2 = NULL;
  bodyPt1 = BodyPt1;
  bodyPt2 = worldPt;
  n = nWorld;

  init();
}

//////////////////////////////////////////////////////////////////////
//
// ~planarPinConstraint
//
//////////////////////////////////////////////////////////////////////
planarPinConstraint::~planarPinConstraint(void) {}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::init(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::init(void) {
  mech = l1->mech;

  if (l2 && l2->mech != l1->mech) {
    otherMechs = new std::vector<mechanism *>;
    otherMechs->push_back(l2->mech);
  }

  links.push_back(l1);
  if (l2) links.push_back(l2);

  if (verboseLevel >= SO_DEBUG) logPrintf("planarPinConstraint::init\n");

  n.normalize();

  px = triple(1, 0, 0) ^ n;
  if (abs(px) < 1e-3) {
    px = triple(0, 1, 0) ^ n;
  }
  px.normalize();
  py = n ^ px;
  py.normalize();

  pxWorld = px;
  pyWorld = py;

  findex = -1;
  resizeJacobian();

  vDotDiff = NULL;
  vDotDiffPx = NULL;
  vDotDiffPy = NULL;

  kp = 100;
  kv = 80;

  C.resize(2);
  Cdot.resize(2);

  C = 0;
  Cdot = 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::createConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::createConstraintEquations(void) {
  if (vDotDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("planarPinConstraint::init");
      logPrintf("svals have already been allocated.\n");
    }
    return 0;
  }

  vDotDiff = new svTripleResult(mech->systemDOFs + 1);
  vDotDiff->name = "vDotDiff";

  *vDotDiff = *l1->vcDotS + vDotTerms;
  *vDotDiff += (*l1->omegaDotS ^ v1);

  if (l2) {
    *vDotDiff -= *l2->vcDotS;
    *vDotDiff -= (*l2->omegaDotS ^ v2);
  }

  vDotDiffPx = new svScalarResult(mech->systemDOFs + 1);
  vDotDiffPy = new svScalarResult(mech->systemDOFs + 1);

  vDotDiffPx->ref();
  vDotDiffPy->ref();
  vDotDiffPx->name = "vDotDiffPx";
  vDotDiffPy->name = "vDotDiffPy";

  *vDotDiffPx = *vDotDiff * pxWorld;
  *vDotDiffPy = *vDotDiff * pyWorld;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::setDynamicValues(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::setDynamicValues(void) {
  triple pt(l1->T(bodyPt1));

  v1 = pt - l1->x;
  vDotTerms = l1->omega ^ (l1->omega ^ v1);

  pxWorld = l1->Tdir(px);
  pyWorld = l1->Tdir(py);

  if (l2) {
    C(0) = pt * pxWorld;
    C(1) = pt * pyWorld;

    pt = l2->T(bodyPt2);
    C(0) -= pt * pxWorld;
    C(1) -= pt * pyWorld;

    v2 = pt - l2->x;
    vDotTerms -= l2->omega ^ (l2->omega ^ v2);

    pt = l1->Tdot(bodyPt1) - l2->Tdot(bodyPt2);
    Cdot(0) = pt * pxWorld;
    Cdot(1) = pt * pyWorld;

  } else {
    pt -= bodyPt2;
    C(0) = pt * pxWorld;
    C(1) = pt * pyWorld;

    pt = l1->Tdot(bodyPt1);
    Cdot(0) = pt * pxWorld;
    Cdot(1) = pt * pyWorld;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("planarPinConstraint::setDynamicValues\n");
    PRINT_TRIPLE(pt);
    PRINT_TRIPLE(l1->T(bodyPt1));
    if (l2) PRINT_TRIPLE(l2->T(bodyPt2));
    PRINT_TRIPLE(px);
    PRINT_TRIPLE(py);
    PRINT_TRIPLE(pxWorld);
    PRINT_TRIPLE(pyWorld);
    PRINT_VECTOR(C);
    PRINT_VECTOR(Cdot);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::eval(int onlyConst)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::eval(int onlyConst) {
#if DO_CHECKS
  if (!vDotDiffPx || !vDotDiffPy) {
    logError("planarPinConstraint::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  vDotDiffPx->eval(onlyConst);
  vDotDiffPy->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("--planarPinConstraint::eval(%d)--\n", onlyConst);
    PRINT_VECTOR(Cdot);
  }
  // Cdot = Jc*(*mech->systemVel);

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(Jc);
    PRINT_VECTOR(*mech->systemVel);
    PRINT_VECTOR(Cdot);
  }

  if (verboseLevel >= SO_DEBUG) print(1);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::deleteConstraintEquations(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::deleteConstraintEquations(void) {
  if (vDotDiffPx) vDotDiffPx->unref();
  if (vDotDiffPy) vDotDiffPy->unref();

  vDotDiffPx = NULL;
  vDotDiffPy = NULL;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void planarPinConstraint::print(int printVal)
//
//////////////////////////////////////////////////////////////////////
void planarPinConstraint::print(int printVal) {
  logPrintf("%s:\n", className());
  if (vDotDiff && !vDotDiff->dirty) vDotDiff->print(printVal);
  if (vDotDiffPx && !vDotDiffPx->dirty) vDotDiffPx->print(printVal);
  if (vDotDiffPy && !vDotDiffPy->dirty) vDotDiffPy->print(printVal);
  logPrintf("%s: ", className());
  if (mech->systemAcc && vDotDiff && !vDotDiff->dirty) {
    vDotDiff->printCollapsed(*mech->systemAcc);
  }
  if (mech->systemAcc && vDotDiffPx && !vDotDiffPx->dirty) {
    vDotDiffPx->printCollapsed(*mech->systemAcc);
  }
  if (mech->systemAcc && vDotDiffPy && !vDotDiffPy->dirty) {
    vDotDiffPy->printCollapsed(*mech->systemAcc);
  }
  PRINT_TRIPLE(pxWorld);
  PRINT_TRIPLE(pyWorld);
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::resize(int newSize)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::resize(int newSize) {
#if DO_CHECKS
  if (!vDotDiffPx || !vDotDiffPy) {
    logError("planarPinConstraint::resize");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("resize: %d -> %d\n", vDotDiff->n, newSize);
  }

  newSize += 1;
  vDotDiffPx->resize(newSize);
  vDotDiffPy->resize(newSize);
  resizeJacobian();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::setDirtyFlags(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::setDirtyFlags(void) {
#if DO_CHECKS
  if (!vDotDiffPx || !vDotDiffPy) {
    logError("planarPinConstraint::setDirtyFlags");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif

  vDotDiffPy->setDirtyFlag();
  vDotDiffPx->setDirtyFlag();
  jdirty = 1;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::updateFlags(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::updateFlags(void) {
  int retval = 1;
#if DO_CHECKS
  if (!vDotDiffPx || !vDotDiffPy) {
    logError("planarPinConstraint::updateFlags");
    logPrintf("svals have not yet been allocated.\n");
    return 0;
  }
#endif
  if (vDotDiffPx->dirty) retval &= vDotDiffPx->updateFlags();
  if (vDotDiffPy->dirty) retval &= vDotDiffPy->updateFlags();

  return retval;
}

int planarPinConstraint::computeLinkJacobian(link *l, matrix &J) {
  // FIXME
  return 1;
}

int planarPinConstraint::computeLinkJacobianT(link *l, matrix &Jt) {
  // FIXME
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// const double *planarPinConstraint::getCoefficients(int whichDof) const
//
//////////////////////////////////////////////////////////////////////
const double *planarPinConstraint::getCoefficients(int whichDof) const {
#if DO_CHECKS
  if (!vDotDiff) {
    logError("planarPinConstraint::eval");
    logPrintf("svals have not been allocated.\n");
    return 0;
  }
#endif

  if (whichDof == 0) {
    return vDotDiffPx->v;
  }
  return vDotDiffPy->v;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::violated(void)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::violated(void) {
  if (l2) {
    if (abs(l1->T(bodyPt1) - l2->T(bodyPt2)) > 5e-3) return -1;
  } else {
    if (abs(l1->T(bodyPt1) - bodyPt2) > 5e-3) return -1;
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// int planarPinConstraint::needsImpulse(int i)
//
//////////////////////////////////////////////////////////////////////
int planarPinConstraint::needsImpulse(int i) {
  return (Cdot(i) > cDotTol && !hasNegLimit(i)) ||
         (Cdot(i) < -cDotTol && !hasPosLimit(i));
}

const linkForceRecord *planarPinConstraint::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    if (l2) frec->next = new linkForceRecord;
  }
  if (!active) return 0;

  vector gf(2);

  getGeneralizedForce(gf);

  frec->f = gf(0) * pxWorld + gf(1) * pyWorld;
  frec->l = l1;
  frec->pt = l1->T(bodyPt1);
  frec->n = 0;
  frec->p = p1;

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(pxWorld);
    PRINT_TRIPLE(pyWorld);
    PRINT_VECTOR(gf);
    logPrintf("applied to link %d:\n", l1->idx);
    PRINT_VECTOR(frec->f);
    PRINT_VECTOR(frec->pt);
    PRINT_VECTOR(frec->n);
  }

  if (l2) {
    linkForceRecord *frec2 = frec->next;
    frec2->l = l2;
    frec2->f = frec->f;
    frec2->f.negate();
    frec2->pt = l2->T(bodyPt2);
    frec2->n = 0;
    frec2->p = p1;

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("applied to link %d:\n", l2->idx);
      PRINT_VECTOR(frec2->f);
      PRINT_VECTOR(frec2->pt);
      PRINT_VECTOR(frec2->n);
    }
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
// limitConstraint - implements unilateral joint limit constraint
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// limitConstraint::limitConstraint(joint *Jt, int Jdim)
//
//////////////////////////////////////////////////////////////////////
limitConstraint::limitConstraint(joint *Jt, int Jdim) {
  jt = Jt;
  jdim = Jdim;
  mech = jt->mech;
  C.resize(1);
  Cdot.resize(1);
  resizeJacobian();
  p1 = jt->c0->p;
  p2 = jt->c1->p;

  tol = 0;
  tol = (jt->max(jdim) - jt->min(jdim)) * 5e-4;
  if (tol < 1e-4) tol = 5e-4;
  active = 0;

  links.push_back(jt->l0);
  links.push_back(jt->l1);

  C = 0;
  Cdot = 0;
}

void limitConstraint::print(int printVal) {
  logPrintf("joint %d->val(%d) >= %g, <= %g\n", jt->idx, jdim, jt->min(jdim),
            jt->max(jdim));
  logPrintf("	(active = %d, sense = %d)\n", active, sense);
}

int limitConstraint::createConstraintEquations(void) {
  gindex = jt->offset + jdim;
  coef.resize(mech->systemDOFs + 1);
  coef = 0;
  return 1;
}

int limitConstraint::resize(int newSize) {
  gindex = jt->offset + jdim;
  coef.resize(newSize + 1);
  coef = 0;
  return 1;
}

int limitConstraint::computeLinkJacobian(link *l, matrix &J) {
  int sign;

  if (l == jt->l1) {
    sign = sense;
  } else {
    sign = -sense;
  }
  triple v = sign * jt->axis[0];

  if (jt->type == joint::PRISMATIC) {
    J.elem(0) = 0;
    J.elem(1) = 0;
    J.elem(2) = 0;
    J.elem(3) = v(0);
    J.elem(4) = v(1);
    J.elem(5) = v(2);
  } else {
    J.elem(0) = v(0);
    J.elem(1) = v(1);
    J.elem(2) = v(2);
    J.elem(3) = 0;
    J.elem(4) = 0;
    J.elem(5) = 0;
  }
  return 1;
}

int limitConstraint::computeLinkJacobianT(link *l, matrix &Jt) {
  int sign;

  if (l == jt->l1) {
    sign = sense;
  } else {
    sign = -sense;
  }
  triple v = sign * jt->axis[0];

  if (jt->type == joint::PRISMATIC) {
    Jt.elem(0) = v(0);
    Jt.elem(1) = v(1);
    Jt.elem(2) = v(2);
    Jt.elem(3) = 0;
    Jt.elem(4) = 0;
    Jt.elem(5) = 0;
  } else {
    Jt.elem(0) = 0;
    Jt.elem(1) = 0;
    Jt.elem(2) = 0;
    Jt.elem(3) = v(0);
    Jt.elem(4) = v(1);
    Jt.elem(5) = v(2);
  }
  return 1;
}

int limitConstraint::eval(int onlyConst) {
  // rather than bother with an s-val, we can compute the coefficients
  // directly--the coeffienct for the joint index is equal to sense,
  // and all others are zero.
  if (active) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("jt%d->pos(%d): %.6f (min = %.6f max = %.6f)\n", jt->idx, jdim,
                jt->pos(jdim), jt->min(jdim), jt->max(jdim));
      logPrintf("----active: %d sense = %d----\n", active, sense);
    }
    coef(gindex + 1) = sense;
  } else
    coef(gindex + 1) = 0;

  return 1;
}

int limitConstraint::violated(void) {
  if (jt->pos(jdim) > jt->max(jdim) + tol ||
      jt->pos(jdim) < jt->min(jdim) - tol) {
    if (constraintVerboseLevel >= SO_INFO) {
      logPrintf("limitConstraint %d violated:  tol = %g\n", jt->idx, tol);
      logPrintf(" jt->pos(%d) = %.3f jt->min(%d) = %.3f jt->max(%d) = %.3f\n",
                jdim, jt->pos(jdim), jdim, jt->min(jdim), jdim, jt->max(jdim));
    }
    return -1;
  }
  if (jt->pos(jdim) > jt->min(jdim) + tol &&
      jt->pos(jdim) < jt->max(jdim) - tol) {
    return 1;
  }
  return 0;
}

const linkForceRecord *limitConstraint::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    frec->next = new linkForceRecord;
  }

  double fc = 0;

  if (active) {
    mechanism *m = mech;
    if (m->parent) m = m->parent;
    fc = m->cs->f(findex);
  }
  if (sense == -1) fc = -fc;

  frec->l = jt->l0;
  jt->computeAppliedForce(jdim, -fc, 0, frec->f, frec->n, frec->pt);
  frec->p = p1;

  linkForceRecord *frec2 = frec->next;
  frec2->l = jt->l1;
  frec2->p = p2;
  jt->computeAppliedForce(jdim, -fc, 1, frec2->f, frec2->n, frec2->pt);
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("limit force: fc = %.3f\n", fc);
    PRINT_TRIPLE(frec2->f);
    PRINT_TRIPLE(frec2->n);
    PRINT_TRIPLE(frec2->pt);
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
//
// jointStictionConstraint - implements unilateral joint stiction
//   constraint
//
//////////////////////////////////////////////////////////////////////
jointStictionConstraint::jointStictionConstraint(joint *Jt, double Fmax,
                                                 int Jdim) {
  jt = Jt;
  mech = jt->mech;
  jdim = Jdim;
  fmax = Fmax;
  C.resize(1);
  Cdot.resize(1);
  resizeJacobian();
  p1 = jt->c0->p;
  p2 = jt->c1->p;

  C = 0;
  Cdot = 0;
  coef = 0;

  vtol = jt->vtol(jdim);

  allocatePosLimits();
  allocateNegLimits();
  _hasPosLimit[0] = _hasNegLimit[0] = 1;
  maxForce[0] = fmax;
  minForce[0] = -fmax;

  links.push_back(jt->l0);
  links.push_back(jt->l1);
}

int jointStictionConstraint::createConstraintEquations(void) {
  gindex = jt->offset + jdim;
  coef.resize(mech->systemDOFs + 1);
  return 1;
}

int jointStictionConstraint::resize(int newSize) {
  gindex = jt->offset + jdim;
  coef.resize(newSize + 1);
  return 1;
}

int jointStictionConstraint::computeLinkJacobian(link *l, matrix &J) {
  // FIXME
  return 1;
}

int jointStictionConstraint::computeLinkJacobianT(link *l, matrix &Jt) {
  // FIXME
  return 1;
}

void jointStictionConstraint::print(int printVal) {
  logPrintf("	active = %d\n", active);
}

const linkForceRecord *jointStictionConstraint::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    frec->next = new linkForceRecord;
  }

  // FINISH
  return frec;
}

//////////////////////////////////////////////////////////////////////
//
// simpleJointConstraint - constrains two joints
//
//////////////////////////////////////////////////////////////////////
simpleJointConstraint::simpleJointConstraint(joint *J1, joint *J2, int Jdim1,
                                             int Jdim2, int Sense) {
  j1 = J1;
  j2 = J2;

  p11 = j1->c0->p;
  p12 = j1->c1->p;
  p21 = j2->c0->p;
  p22 = j2->c1->p;

  mech = j1->mech;
  if (j1->mech != j2->mech) {
    otherMechs = new std::vector<mechanism *>;
    otherMechs->push_back(j2->mech);
  }

  jdim1 = Jdim1;
  jdim2 = Jdim2;

  tol = 0;
  if (j1->useLimits(jdim1)) {
    tol = 1e-4 * (j1->max(jdim1) - j1->min(jdim1));
  } else if (j2->useLimits(jdim2)) {
    tol = 1e-4 * (j2->max(jdim2) - j2->min(jdim2));
  } else {
    tol = M_PI * 1e-4;
  }

  if (Sense > 0) {
    // sense = -1, and we want to constraint j2 and j1 to have identical
    // vel/acc.
    // C = j2 - j1 - (j2,0 - j1,0)
    sense = 1;
    a0 = j2->pos(jdim2) - j1->pos(jdim1);
  } else {
    // sense = -1, and we want to constraint j2 and j1 to have opposite
    // vel/acc
    // C = j2 + j1 - (j2,0 + j1,0)
    sense = -1;
    a0 = j2->pos(jdim2) + j1->pos(jdim1);
  }

  C.resize(1);
  Cdot.resize(1);
  C = 0;
  Cdot = 0;
  resizeJacobian();

  links.push_back(j1->l0);
  links.push_back(j1->l1);
  if (!contains(links, j2->l0)) links.push_back(j2->l0);
  if (!contains(links, j2->l1)) links.push_back(j2->l1);
}

int simpleJointConstraint::setDynamicValues(void) {
  if (sense > 0) {
    C(0) = j2->pos(jdim2) - j1->pos(jdim1) - a0;
    Cdot(0) = j2->vel(jdim2) - j1->vel(jdim1);
  } else {
    C(0) = j2->pos(jdim2) + j1->pos(jdim1) - a0;
    Cdot(0) = j2->vel(jdim2) + j1->vel(jdim1);
  }
  return 1;
}

// if sense == 1,
// we want a = ((jt2->l1->vcDot - jt2->l0->vcDot))*jt2->axis -
//             ((jt1->l1->vcDot - jt1->l0->vcDot))*jt1->axis = 0
// if sense == -1,
// we want a = ((jt2->l1->vcDot - jt2->l0->vcDot))*jt2->axis +
//             ((jt1->l1->vcDot - jt1->l0->vcDot))*jt1->axis = 0
// (s/vcDot/omegaDot/, for revolute)
int simpleJointConstraint::computeLinkJacobian(link *l, matrix &J) {
  double sign;

  J = 0;

  // first see if the link is connected to j1
  if (l == j1->l0 || l == j1->l1) {
    if (l == j1->l0)
      sign = sense;
    else
      sign = -sense;

    if (j1->type == joint::REVOLUTE) {
      J.elem(0) = sign * j1->axis[0](0);
      J.elem(1) = sign * j1->axis[0](1);
      J.elem(2) = sign * j1->axis[0](2);
    } else {
      J.elem(3) = sign * j1->axis[0](0);
      J.elem(4) = sign * j1->axis[0](1);
      J.elem(5) = sign * j1->axis[0](2);
    }
  }

  // see if the link is connected to j2

  if (l == j2->l0 || l == j2->l1) {
    if (l == j2->l1)
      sign = 1;
    else
      sign = -1;
    if (j2->type == joint::REVOLUTE) {
      J.elem(0) += sign * j2->axis[0](0);
      J.elem(1) += sign * j2->axis[0](1);
      J.elem(2) += sign * j2->axis[0](2);
    } else {
      J.elem(3) += sign * j2->axis[0](0);
      J.elem(4) += sign * j2->axis[0](1);
      J.elem(5) += sign * j2->axis[0](2);
    }
  }

  return 1;
}

int simpleJointConstraint::computeLinkJacobianT(link *l, matrix &J) {
  double sign;

  J = 0;

  // first see if the link is connected to j1
  if (l == j1->l0 || l == j1->l1) {
    if (l == j1->l0)
      sign = sense;
    else
      sign = -sense;

    if (j1->type == joint::REVOLUTE) {
      J.elem(3) = sign * j1->axis[0](0);
      J.elem(4) = sign * j1->axis[0](1);
      J.elem(5) = sign * j1->axis[0](2);
    } else {
      J.elem(0) = sign * j1->axis[0](0);
      J.elem(1) = sign * j1->axis[0](1);
      J.elem(2) = sign * j1->axis[0](2);
    }
  }

  // see if the link is connected to j2

  if (l == j2->l0 || l == j2->l1) {
    if (l == j2->l1)
      sign = 1;
    else
      sign = -1;
    if (j2->type == joint::REVOLUTE) {
      J.elem(3) += sign * j2->axis[0](0);
      J.elem(4) += sign * j2->axis[0](1);
      J.elem(5) += sign * j2->axis[0](2);
    } else {
      J.elem(0) += sign * j2->axis[0](0);
      J.elem(1) += sign * j2->axis[0](1);
      J.elem(2) += sign * j2->axis[0](2);
    }
  }

  return 1;
}

int simpleJointConstraint::createConstraintEquations(void) {
  gindex1 = j1->offset + jdim1;
  gindex2 = j2->offset + jdim2;
  coef.resize(mech->systemDOFs + 1);
  coef = 0;
  return 1;
}

int simpleJointConstraint::resize(int newSize) {
  gindex1 = j1->offset + jdim1;
  gindex2 = j2->offset + jdim2;
  coef.resize(newSize + 1);
  coef = 0;
  return 1;
}

void simpleJointConstraint::print(int printVal) {
  logPrintf(" joint %d->pos(%d) = %.3f   %g\n", j1->offset, jdim1,
            j1->pos(jdim1));
  logPrintf(" joint %d->pos(%d) = %.3f   %g\n", j2->offset, jdim2,
            j2->pos(jdim2));
  logPrintf("	a0 = %g, sense = %d)\n", a0);
}

int simpleJointConstraint::eval(int onlyConst) {
  // rather than bother with an s-val, we can compute the coefficients
  // directly
  coef(gindex2 + 1) = 1;
  coef(gindex1 + 1) = -sense;

  return 1;
}

int simpleJointConstraint::violated(void) {
  double val;
  if (sense > 0) {
    val = j2->pos(jdim2) - j1->pos(jdim1) - a0;
  } else {
    val = j2->pos(jdim2) + j1->pos(jdim1) - a0;
  }

  if (val > tol)
    return 1;
  else if (val < -tol)
    return -1;
  return 0;
}

const linkForceRecord *simpleJointConstraint::getForces(void) {
  return NULL;
  linkForceRecord *frec2;
  if (!frec) {
    frec = new linkForceRecord;
    frec->next = new linkForceRecord;
    // frec->next->next = new linkForceRecord;
    // frec->next->next->next = new linkForceRecord;
  }
  vector fc(1);

  getGeneralizedForce(fc);

  // sense == 1  -> accs should have same sign

  frec2 = frec;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("simpleJointConstraint: fc = %.3f\n", fc(0));
  }
#if 0
  frec2->l = j1->l1;
  frec2->p = p12;
  j1->computeAppliedForce(jdim1, fc(0), 1,
			  frec2->f, frec2->n, frec2->pt);

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("link %d part %s -> ", frec2->l->idx, p12->name);
    PRINT_TRIPLE(frec2->n);
  }

  frec2 = frec2->next;

  frec2->l = j2->l1;
  frec2->p = p22;
  j2->computeAppliedForce(jdim2, sense*fc(0), 1,
			  frec2->f, frec2->n, frec2->pt);
  frec2->next = NULL;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("link %d part %s-> ", frec2->l->idx, p22->name);
    PRINT_TRIPLE(frec2->n);
  }
#endif

  frec2->l = j1->l0;
  frec2->p = p11;
  j1->computeAppliedForce(jdim1, -fc(0), 0, frec2->f, frec2->n, frec2->pt);

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("link %d part %s -> ", frec2->l->idx, p11->name);
    PRINT_TRIPLE(frec2->n);
  }
  frec2 = frec->next;

  frec2->l = j2->l0;
  frec2->p = p21;
  j2->computeAppliedForce(jdim2, -sense * fc(0), 0, frec2->f, frec2->n,
                          frec2->pt);

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("link %d part %s -> ", frec2->l->idx, p21->name);
    PRINT_TRIPLE(frec2->n);
  }
  frec2 = frec2->next;

  return frec;
}

//////////////////////////////////////////////////////////////////////
//
// contact constraint - frictionless contact constraint
//
//////////////////////////////////////////////////////////////////////
contactConstraint::contactConstraint(link *L, const triple &Xlink,
                                     const triple &Cworld, const triple &N,
                                     double Tol, part *P) {
  l = L;
  l2 = NULL;
  p = P;
  updateConstants(Xlink, Cworld, N, Tol);

  mech = l->mech;
  C.resize(1);
  Cdot.resize(1);
  C = 0;
  Cdot = 0;
  setDynamicValues();

  resizeJacobian();
  accn = NULL;

  kp = 8;
  kv = 5;
  links.push_back(l);
}

contactConstraint::contactConstraint(link *L, link *L2, const triple &Xlink,
                                     const triple &Xlink2, const triple &N,
                                     double Tol, part *P, part *P2) {
  l = L;
  l2 = L2;
  p = P;
  p = P2;
  updateConstants(Xlink, Xlink2, N, Tol);

  mech = l->mech;
  C.resize(1);
  Cdot.resize(1);
  C = 0;
  Cdot = 0;
  setDynamicValues();

  resizeJacobian();
  acc = NULL;
  accn = NULL;

  links.push_back(l);
  links.push_back(l2);
  kp = 8;
  kv = 5;
}

int contactConstraint::updateConstants(const triple &Xlink,
                                       const triple &Cworld, const triple &N,
                                       double Tol) {
  xlink = Xlink;
  cworld = Cworld;
  n = N;

  n.normalize();
  tx = N ^ triple(1, 0, 0);
  if (abs(tx) < 1e-2) tx = N ^ triple(0, 1, 0);
  tx.normalize();
  ty = n ^ tx;
  ty.normalize();
  tol = Tol;

  return 1;
}

contactConstraint::~contactConstraint(void) {
  // deleteConstraintEquations();
}

void contactConstraint::print(int printVal) {
  logPrintf("contactConstraint (findex = %d)\n", findex);
  setDynamicValues();
  computeJacobian();
  PRINT_TRIPLE(cworld);
  PRINT_TRIPLE(n);
  PRINT_TRIPLE(xworld);
  PRINT_TRIPLE(xlink);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(centripetalAcc);
  if (accn) accn->print(printVal);
  PRINT_VECTOR(C);
  PRINT_VECTOR(Cdot);
  PRINT_MATRIX(Jc);
}

int contactConstraint::computeLinkJacobian(link *l, matrix &J) {
  // FIXME
  return 1;
}

int contactConstraint::computeLinkJacobianT(link *l, matrix &Jt) {
  // FIXME
  return 1;
}

const double *contactConstraint::getCoefficients(int whichDof) const {
  return accn->v;
}

int contactConstraint::eval(int onlyConst) {
  accn->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  if (l2) {
    C(0) = (xworld - xworld2) * n;
  } else {
    C(0) = (xworld - cworld) * n;
  }
  Cdot = Jc * (*mech->systemVel);
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("%s %p: c = %g cdot = %g\n", className(), this, C(0), Cdot(0));
    PRINT_TRIPLE(xworld);
    if (l2) PRINT_TRIPLE(xworld2);
    PRINT_TRIPLE(cworld);
    PRINT_TRIPLE(n);
  }
  if (verboseLevel >= SO_ULTRASPEW) print(1);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int contactConstraint::createConstraintEquations(void)
//   creates the s-val constraint equation that describes the
//   acceleration of the contact (which we want to be zero)
//
//////////////////////////////////////////////////////////////////////
int contactConstraint::createConstraintEquations(void) {
  acc = new svTripleResult(mech->systemDOFs + 1);
  accn = new svScalarResult(mech->systemDOFs + 1);
  acc->ref();
  accn->ref();

  if (l2) {
    // acceleration of the contact point =
    // vcDot + dot(cross(omegaDot, pc), n)
    *acc = (*l->vcDotS + centripetalAcc);
    *acc += (*l->omegaDotS ^ pc);
    *acc -= *l2->vcDotS;
    *acc -= (*l2->omegaDotS ^ pc2);
  } else {
    // acceleration of the contact point =
    // vcDot + dot(cross(omegaDot, pc), n)
    // I forget why crossProdN is left out--maybe because it only depends
    // on velocities? I think it's mentioned in Baraff's SIGGRAPH 94 paper
    *acc = *l->vcDotS + centripetalAcc;
    *acc += (*l->omegaDotS ^ pc);
  }
  *accn = *acc * n;
  return 1;
}

int contactConstraint::deleteConstraintEquations(void) {
  if (acc) acc->unref();
  if (accn) accn->unref();
  acc = NULL;
  accn = NULL;
  return 1;
}

int contactConstraint::setDynamicValues(void) {
  xworld = l->T(xlink);
  if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(xworld);
  pc = xworld - l->x;
  centripetalAcc = (l->omega ^ (l->omega ^ pc));
  if (l2) {
    xworld2 = l2->T(cworld);
    pc2 = xworld2 - l2->x;
    centripetalAcc -= (l2->omega ^ (l2->omega ^ pc));
  }
  jdirty = 1;
  return 1;
}

int contactConstraint::setDirtyFlags(void) {
  accn->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int contactConstraint::updateFlags(void) {
  int retval = 1;
  if (accn->dirty) retval = accn->updateFlags();
  return retval;
}

int contactConstraint::resize(int newSize) {
  accn->resize(newSize + 1);
  acc->resize(newSize + 1);
  return 1;
}

int contactConstraint::correctDrift(int i) const {
  // only correct drift if there's no force limit
  return (!hasPosLimit(i) && C(i) < 0);
}

int contactConstraint::violated(void) {
  double val;
  if (l2) {
    val = (xworld - xworld2) * n;
  } else {
    val = (xworld - cworld) * n;
  }
  if (val > tol) return 1;
  if (val < -tol) return -1;
  return 0;
}

const linkForceRecord *contactConstraint::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
    if (l2)
      frec->next = new linkForceRecord;
    else
      frec->next = NULL;
  }
  frec->l = l;
  frec->p = p;

  mechanism *m = mech;
  if (m->parent) m = m->parent;

  if (!m->usedCS) {
    frec->f = 0;
    frec->n = 0;
    frec->pt = l->x;
    if (l2) {
      frec->next->f = 0;
      frec->next->n = 0;
      frec->next->pt = l2->x;
    }
  } else {
    frec->f = m->cs->f(findex) * n;
    frec->pt = xworld;
    frec->n = 0;
    if (l2) {
      frec->next->f = -m->cs->f(findex) * n;
      frec->next->pt = xworld2;
      frec->next->n = 0;
    }
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
//
// frictionContact - contact with static and/or dynamic friction
//
//////////////////////////////////////////////////////////////////////

frictionContact::frictionContact(void) : contactConstraint() {
  C.resize(3);
  Cdot.resize(3);
  C = 0;
  Cdot = 0;

  dx = dy = 0;
  dirInitialized = 0;
  muS = muD = 0;
  resizeJacobian();
  atForceLimit = 0;
  mech = NULL;
  acc = NULL;
  accn = NULL;
  accx = NULL;
  accy = NULL;
}

frictionContact::frictionContact(link *L, const triple &Xlink,
                                 const triple &Cworld, const triple &N,
                                 double Tol, part *P)
    : contactConstraint(L, Xlink, Cworld, N, Tol, P) {
  C.resize(3);
  Cdot.resize(3);
  C = 0;
  Cdot = 0;
  dx = dy = 0;
  dirInitialized = 0;
  muS = muD = 0;
  resizeJacobian();
  acc = NULL;
  accn = NULL;
  accx = NULL;
  accy = NULL;
}

frictionContact::frictionContact(link *L, link *L2, const triple &Xlink,
                                 const triple &Xlink2, const triple &N,
                                 double Tol, part *P, part *P2)
    : contactConstraint(L, L2, Xlink, Xlink2, N, Tol, P, P2) {
  C.resize(3);
  Cdot.resize(3);
  C = 0;
  Cdot = 0;
  dx = dy = 0;
  dirInitialized = 0;
  muS = muD = 0;
  resizeJacobian();
  acc = NULL;
  accn = NULL;
  accx = NULL;
  accy = NULL;
}

frictionContact::~frictionContact(void) {
  // deleteConstraintEquations();
}

//////////////////////////////////////////////////////////////////////
//
// void frictionContact::computeDirection(vector &f)
//   computes the components of the direction of the frictional force
//
//////////////////////////////////////////////////////////////////////
void frictionContact::computeDirection(vector &f) {
  dx = f(findex + 1);
  dy = f(findex + 2);

  double len = sqrt(dx * dx + dy * dy);
  if (len > 1e-12) len = 1.0 / len;
  dx *= len;
  dy *= len;
}

void frictionContact::print(int printVal) {
  logPrintf("%s (findex = %d)\n", className(), findex);
  setDynamicValues();
  computeJacobian();
  PRINT_TRIPLE(cworld);
  PRINT_TRIPLE(n);
  PRINT_TRIPLE(xworld);
  PRINT_TRIPLE(xlink);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(centripetalAcc);
  if (accn) accn->print(printVal);
  PRINT_VECTOR(C);
  PRINT_VECTOR(Cdot);
  PRINT_MATRIX(Jc);
}

int frictionContact::correctDrift(int i) const {
  // only correct drift if there's no force limit
  if (i != 0 || hasPosLimit(0)) return 0;
  return C(0) < 0;
}

int frictionContact::computeLinkJacobian(link *l, matrix &J) {
  // FIXME
  return 1;
}

int frictionContact::computeLinkJacobianT(link *l, matrix &Jt) {
  // FIXME
  return 1;
}

const double *frictionContact::getCoefficients(int whichDof) const {
  switch (whichDof) {
    case 0:
      return accn->v;
    case 1:
      return accx->v;
    case 2:
      return accy->v;
  }
  if (verboseLevel >= SO_ERRORS) {
    logError("frictionContact::getCoefficients");
    logPrintf("bad index %d (should be 0, 1, or 2)\n", whichDof);
  }
  return NULL;
}

int frictionContact::eval(int onlyConst) {
  accn->eval(onlyConst);
  accx->eval(onlyConst);
  accy->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  C(0) = (xworld - cworld) * n;
  C(1) = (xworld - cworld) * tx;
  C(2) = (xworld - cworld) * ty;
  Cdot = Jc * (*mech->systemVel);

  double vel = sqrt(Cdot(1) * Cdot(1) + Cdot(2) * Cdot(2));
  if (vel > FRICTION_SLIDE_TOL) {
    dx = -Cdot(1);
    dy = -Cdot(2);
    vel = 1.0 / vel;
    dx *= vel;
    dy *= vel;
    sliding = 1;
  } else
    sliding = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("%s %p:\n", className(), this);
    PRINT_VECTOR(C);
    PRINT_VECTOR(Cdot);
    if (sliding) logPrintf("---sliding---  dx = %.3f dy = %.3f\n", dx, dy);
    PRINT_TRIPLE(xworld);
    if (l2) {
      PRINT_TRIPLE(xworld2);
    } else {
      PRINT_TRIPLE(cworld);
    }
    PRINT_TRIPLE(n);
  }
  return 1;
}

int frictionContact::createConstraintEquations(void) {
  if (acc) {
    logError("frictionContact::createConstraintEquations");
    logPrintf("  equations already allocated\n");
    return 0;
  }

  acc = new svTripleResult(mech->systemDOFs + 1);
  accx = new svScalarResult(mech->systemDOFs + 1);
  accy = new svScalarResult(mech->systemDOFs + 1);
  accn = new svScalarResult(mech->systemDOFs + 1);

  acc->ref();
  accx->ref();
  accy->ref();
  accn->ref();

  *acc = *l->vcDotS + centripetalAcc;
  *acc += (*l->omegaDotS ^ pc);
  if (l2) {
    *acc -= *l2->vcDotS;
    *acc -= (*l2->omegaDotS ^ pc2);
  }
  *accx = (*acc * tx);
  *accy = (*acc * ty);
  *accn = (*acc * n);
  return 1;
}

int frictionContact::deleteConstraintEquations(void) {
  if (accx) accx->unref();
  if (accy) accy->unref();
  if (accn) acc->unref();
  if (acc) acc->unref();

  accx = NULL;
  accy = NULL;
  accn = NULL;
  acc = NULL;

  return 1;
}

int frictionContact::setDynamicValues(void) {
  xworld = l->T(xlink);
  if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(xworld);
  pc = xworld - l->x;
  centripetalAcc = l->omega ^ (l->omega ^ pc);
  if (l2) {
    xworld2 = l2->T(cworld);
    pc2 = xworld2 - l2->x;
    centripetalAcc -= l2->omega ^ (l2->omega ^ pc2);
  }

  jdirty = 1;
  return 1;
}

int frictionContact::setDirtyFlags(void) {
  accn->setDirtyFlag();
  accx->setDirtyFlag();
  accy->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int frictionContact::updateFlags(void) {
  int retval = 1;
  if (accn->dirty) retval = accn->updateFlags();
  if (accx->dirty) retval = accx->updateFlags();
  if (accy->dirty) retval = accy->updateFlags();
  return retval;
}

int frictionContact::resize(int newSize) {
  acc->resize(newSize + 1);
  accx->resize(newSize + 1);
  accy->resize(newSize + 1);
  accn->resize(newSize + 1);
  return 1;
}

int frictionContact::satisfied(const vector &a, const vector &f, int j) {
  int ok = 0;
  double ax, ay, fx, fy, fn;

  fn = f(findex);

  // check normal conditions
  if (a(findex) > CONSTRAINT_TOL) {
    // an > 0; fn and ff must == 0
    if (fabs(fn) > CONSTRAINT_TOL) {
      // and fn = 0 -> ok
      return 0;
    }
    if (j == 0) return 1;
    if (fabs(f(findex + j)) > CONSTRAINT_TOL) {
      return 0;
    }
    return 1;
  } else if (fabs(a(findex)) <= CONSTRAINT_TOL) {
    // an == 0
    if (!hasPosLimit(0) || fn < maxForce[findex] * M_CONSTRAINT_TOL) {
      // and there is no force limit, or fn < force limit ->ok
      ok = 1;
    }
  } else {
    // an < 0
    if (hasPosLimit(0) && fabs(fn / maxForce[findex] - 1) <= CONSTRAINT_TOL) {
      // there's a force limit and we're at it
      ok = 1;
    }
  }
  if (j == 0) return ok;

  if (!ok) {
    // either acceleration is negative and we're not at force limit,
    // or acceleration is positive and so is f; these are bad
    return 0;
  }

  // we've made it here, so normal conditions are satisfied
  if (sliding) {
    /*
    if (verboseLevel >= SO_INFO) {
      logPrintf("  checking frictional directions for sliding contact!\n");
    }
    */
    return 1;  // don't bother checking--should be ensured
  }
  // static friction conditions are automatically not satisfied
  // if normal condition isn't satisfied

  ax = a(findex + 1);
  ay = a(findex + 2);
  fx = f(findex + 1);
  fy = f(findex + 2);

  double aa = sqrt(ax * ax + ay * ay);
  double ff = sqrt(fx * fx + fy * fy);

  if (aa <= FRICTION_TOL) {
    if (ff <= FRICTION_TOL || ff <= muS * fn * (1 + FRICTION_TOL)) {
      // tangential acceleration is zero and frictional forces are < limit
      return 1;
    }
    return 0;
  }

  // acceleration is nonzero; frictional force must be partially opposed
  // to acceleration
  if (fx * ax + fy * ay > FRICTION_TOL * aa * ff) return 0;

  if (fabs(ff - muS * fn) <= muS * fn * FRICTION_TOL) {
    // frictional force is suitably opposed to acceleration, and
    // has magnitude equal to muS*fn
    return 1;
  }

  return 0;
}

// returns roots r1, r2 of ax^2 + bx + c = 0
// r1 = smallest nonnegative root, r2 = other root
static int solveQuadratic(double a, double b, double c, double &r1, double &r2,
                          int verboseLevel = SO_ERRORS) {
  if (a == 0.0) {
    r1 = r2 = -c / b;
    if (fabs(b) < CONSTRAINT_TOL && fabs(c) < CONSTRAINT_TOL) {
      r1 = r2 = 0;
      return 1;
    }
    if (r1 < -1e-5) {
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("solveQuadratic");
        logPrintf("  constraint has been broken already.\n");
        logPrintf("  a: %g b: %g c: %g\n", a, b, c);
        logPrintf("  [linear case]\n");
        return 0;
      }
    }
    return 1;
  }

  double det = b * b - 4 * a * c;

  if (fabs(det) < CONSTRAINT_TOL) {
    r1 = r2 = -b / 2 * a;
  } else if (det > 0) {
    r1 = (-b + sqrt(det)) / (2 * a);
    r2 = (-b - sqrt(det)) / (2 * a);
    if (r1 < -CONSTRAINT_TOL || (r1 > r2 && r2 >= -CONSTRAINT_TOL)) {
      // we want the smallest nonnegative root in r1
      double temp = r2;
      r2 = r1;
      r1 = temp;
    }
  } else {
    if (a > 0 && verboseLevel >= SO_WARNINGS) {
      logError("solveQuadratic");
      logPrintf("  complex roots found!\n");
      logPrintf("  debug count: %d\n", constraintDebugCount);
    }
    r1 = r2 = 0;
    return 0;
  }
  if (r1 <= 0 && fabs(r1) < CONSTRAINT_TOL) {  // was <, not <=
    // can't move in this direction, as we'll break a constraint.
    // set r1 to zero.
    r1 = 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  a: %g  b: %g  c: %g\n", a, b, c);
    logPrintf("  r1: %g  r2: %g\n", r1, r2);
  }

  return 1;
}

double frictionContact::computeMaxStep(vector &f, vector &df, int i) {
  double s = -1, s2 = -1;
  int in = findex;
  int ix = findex + 1;
  int iy = findex + 2;
  double muSS = muS * muS;
  int failed = 0;

  double a = sq(df(ix)) + sq(df(iy)) - muSS * sq(df(in));
  double b = 2 * (f(ix) * df(ix) + f(iy) * df(iy) - muSS * f(in) * df(in));
  double c = sq(f(ix)) + sq(f(iy)) - muSS * sq(f(in));

  if (!solveQuadratic(a, b, c, s, s2, verboseLevel)) {
    // no real roots
    if (a <= 0) {
      // we can never hit friction limit for any
      // stepsize (positive *or* negative)
      return HUGE_VAL;
    }
    failed = 1;
  }

  if (s < 0) {
    if (a < 0) {
      // mu(fn+s*dfn) will *always* be greater than ff+s*dff no matter
      // what size step (>= 0) we take
      return HUGE_VAL;
    } else if (fabs(s) <= FRICTION_TOL) {
      // right on the edge of breaking the friction limit; return 0
      return 0;
    } else {
      // we're screwed up somewhere--frictional force will always be
      // greater than normal*mu for any +ve step
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("frictionContact::computeAStep");
        logPrintf("  stepsize < 0 found: s = %g s2 = %g\n", s, s2);
        logPrintf("  debug count: %d\n", constraintDebugCount);
      }
      failed = 1;
    }
  }

  double fx = f(ix) + s * df(ix);
  double fy = f(iy) + s * df(iy);
  double fn = f(in) + s * df(in);
  if (fabs(fx) <= FRICTION_TOL) fx = 0;
  if (fabs(fy) <= FRICTION_TOL) fy = 0;
  if (!failed && sqrt(fx * fx + fy * fy) > muS * fn * (1.0 + FRICTION_TOL)) {
    if (verboseLevel >= SO_WARNINGS) {
      logPrintf("bad s found in computeMaxStep: %g\n", s);
      logPrintf("  ff: %g\n", sqrt(fx * fx + fy * fy));
      logPrintf("u*fn: %g\n", muS * fn);
      logPrintf("  debug count: %d\n", constraintDebugCount);
    }
    failed = 1;
  }

  if (failed && verboseLevel >= SO_WARNINGS) {
    logPrintf("  index %d  muS = %g\n", i, muS);
    logPrintf("  a: %g  b: %g  c: %g\n", a, b, c);
    logPrintf("  fx = %g dfx = %g\n", f(ix), df(ix));
    logPrintf("  fy = %g dfy = %g\n", f(iy), df(iy));
    logPrintf("  fn = %g dfn = %g\n", f(in), df(in));
  }
  if (failed) s = 0;

  return s;
}

double frictionContact::computeAStep(vector &a, vector &da, vector &f,
                                     vector &df, int i) {
  double s, s2;
  if (i == findex) {
    return -a(i) / da(i);
  }
  int ix = findex + 1;
  int iy = findex + 2;

  if (fabs(a(ix)) > FRICTION_TOL)
    s = -a(ix) / da(ix);
  else
    s = 0;

  if (fabs(a(iy)) > FRICTION_TOL)
    s2 = -a(iy) / da(iy);
  else
    s2 = 0;

  if (fabs(a(iy) + s * da(iy)) <= FRICTION_TOL) return s;
  if (fabs(a(ix) + s2 * da(ix)) <= FRICTION_TOL) return s2;

  double A = df(ix) * da(ix) + df(iy) * da(iy);
  double b = df(ix) * a(ix) + f(ix) * da(ix) + df(iy) * a(iy) + f(iy) * da(iy);
  double c = f(ix) * a(ix) + f(iy) * a(iy);

  if (!solveQuadratic(A, b, c, s, s2, verboseLevel)) {
    // no real roots
    if (A <= 0) {
      // we can never break the direction constraint for
      // any stepsize (positive *or* negative)
      return HUGE_VAL;
    } else {
      // FINISH - does anything need to happen here?  (was empty)
    }
  }

  if (s < 0) {
    if (A < 0) {
      // we'll never break the direction constraint for any positive
      // stepsize
      return HUGE_VAL;
    } else if (fabs(s) <= FRICTION_TOL) {
      // right on the edge; consider it to be zero
      return 0;
    } else if (verboseLevel >= SO_WARNINGS) {
      // we've already broken the a*f constraint
      logError("frictionContact::computeAStep");
      logPrintf("  a*f constraint already broken.  s = %g s2 = %g.\n", s, s2);
      logPrintf("ff: (%.4f %.4f) af: (%.4f %.4f)\n", f(ix), f(iy), a(ix),
                a(iy));
      logPrintf("  f*a: %.6f\n", f(ix) * a(ix) + f(iy) * a(iy));
      logPrintf("  constraintDebugCount: %d\n", constraintDebugCount);
    }
    return 0;
  }

  double d = (f(ix) + s * df(ix)) * (a(ix) + s * da(ix)) +
             (f(iy) + s * df(iy)) * (a(iy) + s * da(iy));

  if (fabs(d) > FRICTION_TOL && verboseLevel >= SO_DEBUG) {
    logPrintf("bad step found in computeAStep\n");
    logPrintf("  a: %g  b: %g  c: %g\n", A, b, c);
    logPrintf("  fx = %g dfx = %g\n", f(ix), df(ix));
    logPrintf("  fy = %g dfy = %g\n", f(iy), df(iy));
    logPrintf("  ax = %g dax = %g\n", a(ix), da(ix));
    logPrintf("  ay = %g day = %g\n", a(iy), da(iy));
    if (s < 0) s = 0;
  }

  return s;
}

double frictionContact::computeFStep(vector &a, vector &da, vector &f,
                                     vector &df, int i) {
  double s = -f(i) / df(i);
  if (i == findex) return s;

  s = computeMaxStep(f, df, i);
  if (s < 0) s = 0;
  return s;
}

const linkForceRecord *frictionContact::getForces(void) {
  if (!frec) {
    frec = new linkForceRecord;
  }

  mechanism *m = mech;
  if (m->parent) m = m->parent;

  vector gf(3);
  getGeneralizedForce(gf);

  frec->l = l;
  frec->f = gf(0) * n + gf(1) * tx + gf(2) * ty;
  frec->pt = l->T(xlink);
  frec->n = 0;
  frec->p = p;

  if (verboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(gf);
    PRINT_TRIPLE(frec->f);
    PRINT_TRIPLE(frec->n);
    PRINT_TRIPLE(frec->pt);
  }

  return frec;
}

//////////////////////////////////////////////////////////////////////
//
// rollingContact constructor
//
//////////////////////////////////////////////////////////////////////
rollingContact::rollingContact(link *L, const triple &Xlink,
                               const triple &Cworld, const triple &N,
                               const triple &RotCenter, const triple &RotOmega,
                               double Tol, part *P)
    : frictionContact(L, Xlink, Cworld, N, Tol, P) {
  rotCenter = RotCenter;
  rotOmega = RotOmega;
  cDotTol = 1e-3;
}

rollingContact::rollingContact(link *L, link *L2, const triple &Xlink,
                               const triple &Xlink2, const triple &N,
                               const triple &RotCenter, const triple &RotOmega,
                               double Tol, part *P, part *P2)
    : frictionContact(L, L2, Xlink, Xlink2, N, Tol, P, P2) {
  rotCenter = RotCenter;
  rotOmega = RotOmega;
  cDotTol = 1e-3;
}

int rollingContact::updateConstants(const triple &Xlink, const triple &Cworld,
                                    const triple &N, const triple &RotCenter,
                                    const triple &RotOmega, double Tol) {
  rotCenter = RotCenter;
  rotOmega = RotOmega;

  return frictionContact::updateConstants(Xlink, Cworld, N, Tol);
}

int rollingContact::setDynamicValues(void) {
  triple rad = xworld - rotCenter;
  triple wheelCA = rotOmega ^ (rotOmega ^ rad);

  frictionContact::setDynamicValues();
  centripetalAcc -= n * (n * wheelCA);
  return 1;
}

int rollingContact::eval(int onlyConst) {
  int retval = frictionContact::eval(onlyConst);
  triple rad = xworld - rotCenter;
  // triple wheelCA = rotOmega ^ (rotOmega ^ rad);

  Cdot(0) -= n * (rotOmega ^ rad);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int addJointConstraints(void)
//
//////////////////////////////////////////////////////////////////////
int addJointConstraints(mechanism *m,
                        std::vector<limitConstraint *> *jointConstraints) {
  int i, j;

  if (!m->ds) {
    logError("addJointConstraints");
    logPrintf("  m->ds is NULL.  You must first add the mechanism\n");
    logPrintf("  to a dynamicSystem\n");
    return 0;
  }

  for (i = 0; i < m->numJoints(); i++) {
    joint *jt = m->getJoint(i);
    for (j = 0; j < jt->dim(); j++) {
      if (!jt->limits || !jt->limits[j]) continue;
      limitConstraint *jlc = new limitConstraint(jt, j);
      jlc->verboseLevel = constraintVerboseLevel;

      if (!m->ds->addObject(jlc)) {
        logError("mechanism::addJointConstraints");
        logPrintf("  failed add constraint for joint %d, dim %d\n", i, j);
        delete jlc;
        return 0;
      }
      if (jointConstraints) jointConstraints->push_back(jlc);
    }
  }
  return 1;
}

void getBodyPtJacobian(matrix &J, const triple &bodyPt, link *l) {}
