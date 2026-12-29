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
//   $Id: part.cxx,v 1.18 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: part.cxx,v $
//   Revision 1.18  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

// TEMP
#include <dynoSvals.h>

//////////////////////////////////////////////////////////////////////////
// part class functions
//////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// Constructor.  Creates empty lists and initializes important fields.
//
/////////////////////////////////////////////////////////////////////////////
part::part(void) {
  as = NULL;
  parent = NULL;
  root = NULL;
  l = NULL;
  name = NULL;
  owner = NULL;
  frecs = NULL;
  parentConnector = NULL;

  Ibody.resize(3, 3);
  com = 0;
  mass = 0;

  bpolyList = NULL;
  dpolyList = NULL;
  mpolyList = new std::vector<mpoly *>;
  children = new std::vector<part *>;
  connectors = new std::vector<connector *>;
}

/////////////////////////////////////////////////////////////////////////////
//
// Destructor.  Frees lists allocated by constructor, and the elements
// in the lists.
//
/////////////////////////////////////////////////////////////////////////////
part::~part(void) {
  int i;
  connector *c;

  for (i = 0; i < isize(*connectors); i++) {
    c = getConnector(i);
    delete c;
    i--;  // connector destructor removes the connector from the list
  }

  for (i = 0; i < isize(*children); i++) {
    getChild(i)->parent = NULL;
  }

  if (mpolyList) {
    for (i = 0; i < isize(*mpolyList); i++) {
      delete getMPoly(i);
    }
  }

  if (bpolyList) {
    for (i = 0; i < isize(*bpolyList); i++) {
      delete getBPoly(i);
    }

    delete bpolyList;
  }

  if (dpolyList) {
    for (i = 0; i < isize(*dpolyList); i++) {
      delete getDPoly(i);
    }

    delete dpolyList;
  }

  if (parent) removeValue(*parent->children, this);
  if (as) removeValue(*as->parts, this);
  if (l) removeValue(*l->parts, this);

  if (mpolyList) delete mpolyList;
  delete children;
  delete connectors;
}

quaternion part::convertToLinkCoords(quaternion &partQ) {
  tmatrix rot(partQ);
  rot = toLink * rot;

  quaternion toLinkQ(toLink);
  quaternion qlink2 = toLinkQ * partQ;

  quaternion qlink(rot);
  if (abs(qlink2 - qlink) > 1e-6) {
    logPrintf("ARGH - convertToLinkCoords\n");
    PRINT_QUATERNION(qlink);
    PRINT_QUATERNION(qlink2);
  }
  return qlink;
}

void part::addMPolyList(std::vector<mpoly *> *p) {
  for (int i = 0; i < isize(*p); i++) {
    addMPoly((*p)[i]);
  }
}

void part::addDPolyList(std::vector<mpoly *> *p) {
  for (int i = 0; i < isize(*p); i++) {
    addDPoly((*p)[i]);
  }
}

void part::addBPolyList(std::vector<mpoly *> *p) {
  for (int i = 0; i < isize(*p); i++) {
    addBPoly((*p)[i]);
  }
}

int part::computeConnectionForces(const triple &linkVcDot,
                                  const triple &linkOmegaDot,
                                  triple &parentConnectorPos) {
  static matrix I(3, 3);
  triple pc = l->T(com);
  triple f, n;
  int i;

  if (parentConnector) {
    parentConnectorPos = parentConnector->computePosition();
    // parentConnector->getOtherConnector()->computePosition();
  } else {
    parentConnectorPos = pc;
  }

#if 0
  if (name) {
    logPrintf("\n\n### part %s: computeConnectionForces", name);
  } else {
    logPrintf("\n\n### part %p: computeConnectionForces", this);
  }
  logPrintf("  children: %d\n  ", numChildren());
  PRINT_TRIPLE(parentConnectorPos);
#endif

  // compute connector forces for child parts
  for (i = 0; i < numChildren(); i++) {
    part *p = getChild(i);
    connection *c = p->parentConnector->getConnection();

    triple pchild;

    // part belongs to this link; recurse now to compute connector
    // forces
#if 0	
    logPrintf("  \nchild %d: isJoint = %d\n", i, c->isJoint());
    logPrintf("***recursing from %s (%p) ***\n", name, this);
#endif

    p->computeConnectionForces(linkVcDot, linkOmegaDot, pchild);

#if 0
    logPrintf("***returning to %s (%p) ***\n", name, this);

    PRINT_TRIPLE(pchild);
    PRINT_TRIPLE(parentConnectorPos);
    PRINT_TRIPLE(c->fc);
    PRINT_TRIPLE(c->nc);
#endif
    f += c->fc;
    n += c->nc;
    n += (pchild - parentConnectorPos) ^ c->fc;
  }

  // compute connector forces for child parts
  for (i = 0; i < l->numJoints(); i++) {
    joint *jt = l->getJoint(i);
    if (jt->c0->p != this) continue;
#if 0
    logPrintf("  found joint connected to this part: %d\n", jt->idx);

    PRINT_TRIPLE(jt->origin);
    PRINT_TRIPLE(parentConnectorPos);
    PRINT_TRIPLE(jt->fc);
    PRINT_TRIPLE(jt->nc);
#endif
    f += jt->fc;
    n += jt->nc;
    n += (jt->origin - parentConnectorPos) ^ jt->fc;
  }

#if 0
  logPrintf("--after adding joint forces--\n");
  PRINT_TRIPLE(f);
  PRINT_TRIPLE(n);
#endif

  linkForceRecord *rec = frecs;

  while (rec) {
#if 0
    logPrintf("  record %p\n", rec);
    PRINT_TRIPLE(rec->f);
    PRINT_TRIPLE(rec->n);
    PRINT_TRIPLE(rec->pt);
#endif
    f -= rec->f;
    n -= rec->n;
    n -= (rec->pt - parentConnectorPos) ^ rec->f;
    rec = rec->next;
  }

#if 0
  logPrintf("--after adding external forces--\n");
  PRINT_TRIPLE(f);
  PRINT_TRIPLE(n);
#endif

  computeWorldspaceInertia(l->r, I, Ibody);

  triple comArm = pc - l->x;

  triple vcDot =
      linkVcDot + (linkOmegaDot ^ comArm) + (l->omega ^ (l->omega ^ comArm));

#if 0
  PRINT_TRIPLE(pc - l->x);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(l->x);
  LPRINT_TRIPLE(vcDot);
  PRINT_TRIPLE(linkVcDot);
  PRINT_TRIPLE(linkOmegaDot);
#endif

  if (parentConnector) {
    if (!parentConnector->getConnection()->isJoint()) {
      triple F = vcDot * mass;
      parentConnector->getConnection()->fc = f + F;
      parentConnector->getConnection()->nc = n + I * linkOmegaDot +
                                             (l->omega ^ (I * l->omega)) +
                                             ((pc - parentConnectorPos) ^ F);
#if 0
      logPrintf("finalized forces for part %s:\n", name);
      PRINT_TRIPLE(f);
      PRINT_TRIPLE(F);
      PRINT_TRIPLE(parentConnector->getConnection()->fc);
      PRINT_TRIPLE(parentConnector->getConnection()->nc);
#endif
    } else {
      triple F = vcDot * mass;
      triple FC = f + F;
      triple NC = n + I * linkOmegaDot + (l->omega ^ (I * l->omega)) +
                  ((pc - parentConnectorPos) ^ F);

      triple Ferror = FC - parentConnector->getConnection()->fc;
      triple Nerror = NC - parentConnector->getConnection()->nc;
      if (abs(Ferror) > 1e-3 || abs(Nerror) > 1e-3) {
        l->FS->printCollapsed(*l->mech->systemAcc);
        PRINT_TRIPLE(linkVcDot * l->mass);
        PRINT_TRIPLE(f);
        PRINT_TRIPLE(F);
        PRINT_TRIPLE(FC);
        PRINT_TRIPLE(NC);
        PRINT_TRIPLE(Ferror);
        PRINT_TRIPLE(Nerror);
        PRINT_TRIPLE(parentConnector->getConnection()->fc);
        PRINT_TRIPLE(parentConnector->getConnection()->nc);
      }
    }
  }
#if 0
  else {
    logPrintf("  --> no parent connector\n");
  }
#endif

  return 1;
}
