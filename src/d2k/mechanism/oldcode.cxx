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

class halfspace {
public:
  triple n;
  double d;

  int isInside(const triple &pt) {
    return (((pt*n) - d) <= 0);
  }
};


int computePolyGridSize(ptrList *mpolys,
			int ncells[3],
			triple &min, triple &max,
			triple &cellDim,
			double &cellVol) {
  int i, j, maxDim;
  double maxSize, size;
  
  if (mpolys->n == 0) {
    bzero(ncells, 3*sizeof(int));
    min = 0;
    max = 0;
    cellDim = 0;
    cellVol = 0;
    return 0;
  }

  for (j = 0; j < mpolys->n; j++) {
    mpoly *mp = (mpoly *)(mpolys->list[j]);
    Polyhedron *p = mp->p;

    if (j == 0) min = max = p->vertices[0];

    for (i = 1; i < p->nvertices; i++) {
      if (p->vertices[i](0) < min(0)) min(0) = p->vertices[i](0);
      else if (p->vertices[i](0) > max(0)) max(0) = p->vertices[i](0);

      if (p->vertices[i](1) < min(1)) min(1) = p->vertices[i](1);
      else if (p->vertices[i](1) > max(1)) max(1) = p->vertices[i](1);
      
      if (p->vertices[i](2) < min(2)) min(2) = p->vertices[i](2);
      else if (p->vertices[i](2) > max(2)) max(2) = p->vertices[i](2);
    }
  }

  maxDim = 0;
  maxSize = max(0)-min(0);

  size = max(1)-min(1);
  if (size > maxSize) {
    maxSize = size;
    maxDim = 1;
  }
  
  size = max(2)-min(2);
  if (size > maxSize) {
    maxSize = size;
    maxDim = 2;
  }

  cellVol = 1.0;
  for (i = 0; i < 3; i++) {
    size = max(i)-min(i);
    if (i == maxDim) ncells[i] = linkNumCells;
    else {
      ncells[i] = (size/maxSize)*linkNumCells;
      if (ncells[i] < linkMinCells) ncells[i] = linkMinCells;
    }
    cellDim(i) = size/ncells[i];
    cellVol *= cellDim(i);
  }

  return 1;
}

int link::computeInertials(void) {
  int ncells[3];
  triple min, max, cellDim;
  double cellVol;
  int xi, yi, zi;
  triple pt;
  triple c = 0; // com
  double m = 0; // mass
  matrix Ib(3, 3);

  bzero(Ib.elem(), 9*sizeof(double));
  
  for (int i = 0; i < numPolys(); i++) {
    mpoly *mp = getMPoly(i);
    if (!mp->hs) mp->computeHalfspaces();
  }

  if (!computePolyGridSize(mpolyList, ncells, min, max, cellDim, cellVol)) {
    return 0;
  }

  pt(0) = min(0)+cellDim(0)/2;
  for (xi = 0; xi < ncells[0]; xi++, pt(0) += cellDim(0)) {

    pt(1) = min(1)+cellDim(1)/2;
    for (yi = 0; yi < ncells[1]; yi++, pt(1) += cellDim(1)) {

      pt(2) = min(2)+cellDim(2)/2;
      for (zi = 0; zi < ncells[2]; zi++, pt(2) += cellDim(2)) {

	for (i = 0; i < numPolys(); i++) {
	  mpoly *mp = getMPoly(i);

	  if (mp->isInside(pt)) {
	    double cellMass = mp->density*cellVol;
	    c += pt*cellMass;
	    m += cellMass;
	    Ib(0, 0) += cellMass*(pt(1)*pt(1)+pt(2)*pt(2));
	    Ib(1, 1) += cellMass*(pt(0)*pt(0)+pt(2)*pt(2));
	    Ib(2, 2) += cellMass*(pt(0)*pt(0)+pt(1)*pt(1));
	    Ib(0, 1) -= cellMass*(pt(0)*pt(1));
	    Ib(0, 2) -= cellMass*(pt(0)*pt(2));
	    Ib(1, 2) -= cellMass*(pt(1)*pt(2));
	    break;
	    // assign the others later
	  }
	}
      }
    }
  }
  c /= m;

  // whip out that Parallel Axis Theorem to fix things up now
  // that we know the com
  Ib(0, 0) -= m*(c(1)*c(1) + c(2)*c(2));
  Ib(1, 1) -= m*(c(0)*c(0) + c(2)*c(2));
  Ib(2, 2) -= m*(c(0)*c(0) + c(1)*c(1));

  Ib(0, 1) += m*c(0)*c(1);
  Ib(0, 2) += m*c(0)*c(2);
  Ib(1, 2) += m*c(1)*c(2);

  Ib(1, 0) = Ib(0, 1);
  Ib(2, 0) = Ib(0, 2);
  Ib(2, 1) = Ib(1, 2);

  logPrintf("m: %.6f\n", m);
  LPRINT_TRIPLE(c);
  LPRINT_MATRIX(Ib);

  logPrintf("*** mdiff: %.6f\n", fabs(m-mass)/fabs(mass));
  logPrintf("*** cdiff: %.6f\n", abs(c-com)/abs(com));
  logPrintf("*** Idiff: %.6f\n", (Ib-Ibody).det()/Ibody.det());

  return 1;
}


#if 0
//////////////////////////////////////////////////////////////////////
//
// void mpoly::computeHalfspaces(void) - computes 
//   a halfspace for each face of the polyhedron.  uses first 3
//   vertices to compute plane equation; other vertices are ignored
//
//////////////////////////////////////////////////////////////////////
int mpoly::computeHalfspaces(void) {
  int i;

  if (hs) {
    logWarning("mpoly::computeHalfspaces");
    logPrintf("computeHalfspaces already called for mpoly %p.\n", this);
    return 0;
  }

  hs = new halfspace[p->nfaces];

  for (i = 0; i < p->nfaces; i++) {
    PolyhedronFace *f = &p->faces[i];

    triple v1 = p->vertices[f->indices[2]] - p->vertices[f->indices[1]];
    triple v2 = p->vertices[f->indices[0]] - p->vertices[f->indices[1]];
    hs[i].n = normalize(v1 ^ v2);
    hs[i].d = p->vertices[f->indices[0]] * hs[i].n;
  }

  return 1;
}
#endif

// uses disp, lx[0], ly[0], lz[1]
void joint::makeRevoluteCExpr(void) {
  triple pos1 = getVectorFromTmatrix(bframe[0], 3);
  triple pos2 = getVectorFromTmatrix(bframe[1], 3);
  triple temp;

  disp = BodyPoint(*(l[1]), pos2) - BodyPoint(*(l[0]), pos1);
  lx[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 0));
  lx[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 0));
  ly[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 1));
  ly[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 1));
  lz[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 2));
  lz[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 2));

  // keep z perpendicular to x
  CExpr dirxz = lx[0]*lz[1];

  // keep z perpendicular to y
  CExpr diryz = ly[0]*lz[1];

  CExpr final(disp, dirxz, diryz);

  constraints->addPtr(new EConstraint(final));
}

// uses disp, lx[0], ly[0], ly[1], lz[1]
void joint::makePrismaticCExpr(void) {
  triple pos1 = getVectorFromTmatrix(bframe[0], 3);
  triple pos2 = getVectorFromTmatrix(bframe[1], 3);
  /*
  logPrintf("Prismatic constraint: %d -> %d (%p -> %p)\n",
	 l[0]->id, l[1]->id, l[0], l[1]);
	 */
  disp = BodyPoint(*(l[1]), pos2) - BodyPoint(*(l[0]), pos1);
  lx[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 0));
  lx[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 0));
  ly[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 1));
  ly[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 1));
  lz[0] = BodyDir(*(l[0]), getVectorFromTmatrix(bframe[0], 2));
  lz[1] = BodyDir(*(l[1]), getVectorFromTmatrix(bframe[1], 2));

  // keep z perpendicular to x
  CExpr dirxz = lx[0]*lz[1];
  
  // keep z perpendicular to y
  CExpr diryz = ly[0]*lz[1];
  
  // keep x perpendicular to y
  CExpr dirxy = lx[0]*ly[1];
  
  // keep x displacement zero
  CExpr xdispl = disp * lx[0];
  
  // keep y displacement zero
  CExpr ydispl = disp * ly[0];

  CExpr dir(dirxz, diryz, dirxy);
  CExpr final(dir, xdispl, ydispl);
  
  // add final constraint
  constraints->addPtr(new EConstraint(final));
}

// uses disp, lz[1]
void joint::makePrismaticLimit(void) {
  // compute displacement vector
  /*
  logPrintf("Prismatic limit: %d -> %d   %lf, %lf\n",
	 l[0]->id, l[1]->id, min, max);
	 */
  CExpr zdisp = disp*lz[1];

  CExpr maxBarrier(max - zdisp);
  CExpr minBarrier(zdisp - min);

  barriers->addPtr(new Barrier(maxBarrier));
  barriers->addPtr(new Barrier(minBarrier));
}

// uses lx[0], lx[1]
void joint::makeRevoluteLimit(void) {
  CExpr ang = lx[0]*lx[1];
/*
  logPrintf("l[0]: %p   l[1]: %p\n", l[0], l[1]);
  logPrintf("ang: %p\n", ang);
  fflush(stdout);
*/
  barriers->addPtr(new Barrier(ang - cos(min)));
  barriers->addPtr(new Barrier(cos(max) - ang));
}

void joint::update(void) {
  triple x1, x2, y1;

  matrixCurrent = false;
  if (type == PRISMATIC) {
    // compute displacement vector
    val = disp->value * lz[1]->value;
    dval = *(disp->velocity) * lz[1]->value;

#if 0
    x1 = l[1]->T(getVectorFromTmatrix(bframe[1], 3)) - 
      l[0]->T(getVectorFromTmatrix(bframe[0], 3));
    // get z axis
    x2 = l[0]->Tdir(0, getVectorFromTmatrix(bframe[0], 2));
    // compute projection of displacement onto axis
    val = x1*x2;

    // compute displacement velocity
    x1 = l[1]->Tdot(getVectorFromTmatrix(bframe[1], 3)) - 
      l[0]->Tdot(getVectorFromTmatrix(bframe[0], 3));
    // get z axis
    dval = x1*x2;
    cout << "displacement: " << x1 << "\nz: " << x2 << '\n' << flush;
    cout << "velocity: " << x1 << "\ndval: " << dval << '\n' << flush;
#endif
  } else {
#if 0    
    // x1 and y1 form a 2D basis
    x1 = l[0]->Tdir(0, getVectorFromTmatrix(bframe[0], 0));
    y1 = l[0]->Tdir(0, getVectorFromTmatrix(bframe[0], 1));
    x2 = l[1]->Tdir(0, getVectorFromTmatrix(bframe[1], 0));

    dval = (l[1]->omega - l[0]->omega) * 
      l[0]->Tdir(0, getVectorFromTmatrix(bframe[0], 2));
#endif

    // use projections of x2 onto x1 and y1 to compute angle
    if (!useLimits && bs) lx[1]->update(CExpression::POSITION, *bs);

    val = atan2(lx[1]->value*ly[0]->value, lx[1]->value*lx[0]->value);
    triple temp = lz[1]->value;
    dval = temp * (l[1]->omega - l[0]->omega);
/*
    cout << "vector: " << temp << "\n" << flush;

    logPrintf("dval: %.3lf\n", dval);
*/
  }
}
// from mechanism.h
class actuator;

class joint {
  //...
  actuator *act;
  //...
}


class actuator : public Influence {
public:
  int usingKi;
  joint *j;
  double vwt;
  double force, pos, maxForce, errorThresh, maxDerror;
  double contForce, maxVel, efficiency;
  double ks, kd, ki;
  double lastPos, lastError, errorSum, derror, lastTime;
  double fa;
  
  actuator(joint *j);
  ~actuator(void);

  void ignore(Body &);
  void update(void);
};


//from joint.cxx



//////////////////////////////////////////////////////////////////////
//
// actuator class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
actuator::actuator(joint *J) {
  j = J;
  vwt = 0.9;
  active = false;
  usingKi = false;
  force = 0;
  pos = lastPos = 0;
  errorSum = lastError = 0;
  derror = 0;
  fa = 0;


  // clipping thresholds
  errorThresh = 0.01;
  maxDerror = 10;
  maxForce = 100;
  efficiency = 1.0;
  maxVel = 1e6;
  contForce = 100;

  // control parameters
  ks = 0.05;
  kd = 2.0*sqrt(ks);
  ki = 0.02;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
actuator::~actuator(void) {
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void actuator::ignore(Body &b) {
  if (&b == j->l[0] || &b == j->l[1]) {
    active = false;
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void actuator::update(void) {
  triple z, F, T;
  vector gf(6), gf1(6), gf2(6);
  register link *l1, *l2;
  double error, dt;

  lastPos = pos;
  j->update();
  l1 = j->l[0];
  l2 = j->l[1];

  if (bs && bs->dynamic) {
    switch(j->actuation) {
    case joint::PASSIVE:
      return;
    case joint::FORCE:
      fa = force;
      if (fabs(fa) > maxForce) {
	if (fa < 0) fa = -maxForce;
	else fa = maxForce;
      }
      z = j->lz[1]->value * fa;
      break;
    case joint::POSITION:
      dt = j->bs->current_time - lastTime;
      lastTime = j->bs->current_time;
      if (j->bs->current_time == 0.0 || dt < 1e-6) return;
      error = pos - j->val;
      derror = derror*vwt + (1.0-vwt) * ((lastPos-pos)/dt - j->dval);
      if (fabs(derror) > maxDerror) derror = 0;
      
      fa = ks*error + kd*derror;
      
      if (fabs(error) < errorThresh) {
	if (!usingKi) {
	  logPrintf("Using integral term\n");
	  errorSum = 0;
	  usingKi = true;
	}
	errorSum += error*dt;
	fa += ki*errorSum;
      } else if (usingKi && fabs(error) > 10*errorThresh) {
	usingKi = false;
	logPrintf("Disabling integral term\n");
      }
      
      if (abs(fa) > maxForce) {
	if (fa < 0) fa = -maxForce;
	else fa = maxForce;
      }
      z = j->lz[1]->value * fa;//l1->Tdir(0, triple(0, 0, fa));
      lastError = error;
      break;
    case joint::VELOCITY:
      break;
    }
    
    if (j->type == joint::PRISMATIC) {
      gf1 = l1->point_force(getVectorFromTmatrix(j->bframe[0], 3), -z);
      gf2 = l2->point_force(getVectorFromTmatrix(j->bframe[1], 3), z);
    } else {
      gf1 = vector(6, 0.0, 0.0, 0.0,
		   -z(0) - j->l[0]->omega(0)*.02, 
		   -z(1) - j->l[0]->omega(1)*.02, 
		   -z(2) - j->l[0]->omega(2)*.02);
      gf2 = vector(6, 0.0, 0.0, 0.0,
		   z(0) - j->l[1]->omega(0)*.02, 
		   z(1) - j->l[1]->omega(1)*.02, 
		   z(2) - j->l[1]->omega(2)*.02);
    }
  } else {
    // quasi-static motions
    switch(j->actuation) {
    case joint::PASSIVE:
      return;
    case joint::FORCE:
      break;
    case joint::POSITION:
      break;
    case joint::VELOCITY:
      break;
    }
  }
  exert_force(*l1, gf1);
  exert_force(*l2, gf2);
}

// in joint::init()
  /*
  act = new actuator(this);
  act->active = true;
  */

  //bs->BodySystem::add(*act);
  if (bs) {
    //bs->disallow_intersection(*l[0], *l[1]);
    bs->add(*act);
  }


// in joint::~joint
  if (act && bs) {
    bs->remove(*act);
  }

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void joint::setForceCmd(double f) {
  actuation = joint::FORCE;
  act->force = f;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void joint::setPositionCmd(double p) {
  actuation = joint::POSITION;
  act->pos = p;
}



// from mechanism.cxx

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::saveState(vector &state) {
  int i, j, k;
  link *l;
  joint *jt;
  actuator *act;

  i = 0;

  for (j = 0; j < links->n; j++) {
    l = getLink(j);

    // save position
    for (k = 0; k < 3; k++) state(i++) = l->x(k);

    // save velocity
    for (k = 0; k < 3; k++) state(i++) = l->v(k);

    // save orientation
    state(i++) = l->Q.i;
    state(i++) = l->Q.j;
    state(i++) = l->Q.k;
    state(i++) = l->Q.r;

    // save angular velocity
    for (k = 0; k < 3; k++) state(i++) = l->omega(k);
  }

  for (j = 0; j < joints->n; j++) {
    jt = getJoint(j);

    state(i++) = jt->val;
    state(i++) = jt->dval;

    // the actuator class has been removed
    if (jt->actuation == joint::PASSIVE) {
      i += 8;
    } else {
      act = jt->act;
      state(i++) = act->force;
      state(i++) = act->pos;
      state(i++) = act->lastPos;
      state(i++) = act->lastError;
      state(i++) = act->errorSum;
      state(i++) = act->derror;
      state(i++) = act->lastTime;
      state(i++) = act->fa;
    }
  }
}


/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setState(const vector &state) {
  int i, j, k;
  link *l;
  joint *jt;
  actuator *act;

  i = 0;

  for (j = 0; j < links->n; j++) {
    l = getLink(j);

    // set position
    for (k = 0; k < 3; k++) l->x(k) = state(i++);

    // set velocity
    for (k = 0; k < 3; k++) l->v(k) = state(i++);

    // set orientation
    l->Q.i = state(i++);
    l->Q.j = state(i++);
    l->Q.k = state(i++);
    l->Q.r = state(i++);
    l->r = matrix(l->Q);
    // set angular velocity
    for (k = 0; k < 3; k++) l->omega(k) = state(i++);
  }

  for (j = 0; j < joints->n; j++) {
    jt = getJoint(j);

    jt->val = state(i++);
    jt->dval = state(i++);

    if (jt->actuation == joint::PASSIVE) {
      i += 8;
    } else {
      act = jt->act;
      act->force = state(i++);
      act->pos = state(i++);
      act->lastPos = state(i++); 
      act->lastError = state(i++);
      act->errorSum = state(i++);
      act->derror = state(i++);
      act->lastTime = state(i++);
      act->fa = state(i++);
    }
  }
}
