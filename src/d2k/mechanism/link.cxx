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

#include <mechLocal.h>
#pragma hdrstop

#include <ptrHash.h>
#include <configuration.h>
#include <time.h>

const int linkNumCells = 2000;
const int linkMinCells = 5;

class intersection {
public:
  double x, y, z;
  mpoly *mp;
  intersection *next;

  intersection(double X, double Y, double Z, mpoly *MP) {
    x = X;
    y = Y;
    z = Z;
    mp = MP;
  }
};

static intersection *freeIntersectionList = NULL;

static intersection *newIntersection(double X, double Y, double Z, 
				     mpoly *MP) {
  if (freeIntersectionList) {
    intersection *i = freeIntersectionList;
    freeIntersectionList = freeIntersectionList->next;
    i->x = X;
    i->y = Y;
    i->z = Z;
    i->mp = MP;
    return i;
  }
  intersection *i = new intersection(X, Y, Z, MP);
  return i;
}

static void deleteIntersection(intersection *i) {
  i->next = freeIntersectionList;
  freeIntersectionList = i;
}

// result = a*transpose(b)
// assumes matrices are 3x3
static void fastSymMultiplyT(double *result, const double *a, const double *b) {
#if 0
  for (int i = 0; i < 3; i++) {
    result[0] = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    result[1] = a[0]*b[3] + a[1]*b[4] + a[2]*b[5];
    result[2] = a[0]*b[6] + a[1]*b[7] + a[2]*b[8];
    a += 3;
    result += 3;
  }
#else
  result[0] = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
  result[1] = a[0]*b[3] + a[1]*b[4] + a[2]*b[5];
  result[2] = a[0]*b[6] + a[1]*b[7] + a[2]*b[8];
  result[3] = a[3]*b[0] + a[4]*b[1] + a[5]*b[2];
  result[4] = a[3]*b[3] + a[4]*b[4] + a[5]*b[5];
  result[5] = a[3]*b[6] + a[4]*b[7] + a[5]*b[8];
  result[6] = a[6]*b[0] + a[7]*b[1] + a[8]*b[2];
  result[7] = a[6]*b[3] + a[7]*b[4] + a[8]*b[5];
  result[8] = a[6]*b[6] + a[7]*b[7] + a[8]*b[8];
#endif	
}

// result = a*b
// assumes matrices are 3x3
// NOTE: assumes result is symmetric (which is true since we're
// just using this for inertia matrices)
static void fastSymMultiply(double *result, const double *a, const double *b) {
#if 0
  for (int i = 0; i < 3; i++) {
    result[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    result[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    result[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    a += 3;
    result += 3;
  }
#else
    result[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    result[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    result[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    //result[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
    result[3] = result[1];
    result[4] = a[3]*b[1] + a[4]*b[4] + a[5]*b[7];
    result[5] = a[3]*b[2] + a[4]*b[5] + a[5]*b[8];
    //result[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
    //result[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
    result[6] = result[2];
    result[7] = result[5];
    result[8] = a[6]*b[2] + a[7]*b[5] + a[8]*b[8];
#endif
}

// assumes matrices are 3x3
void computeWorldspaceInertia(matrix &r, matrix &I, matrix &Ibody) {
  static double temp[9];

  fastSymMultiplyT(temp, Ibody.elem(), r.elem());
  fastSymMultiply(I.elem(), r.elem(), temp);
}



//////////////////////////////////////////////////////////////////////
//
// link class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
link::link(void) {
  parent = NULL;
  parentJoint = NULL;
  parts = new ptrList(3);
  joints = new ptrList(2);
  children = new ptrList(2);
  msegs = new ptrList(2);
  mpolyList = new ptrList(3); 
  lpolyList = NULL;
  id = 0;
  /*
    lowDetail = NULL;
    polys = NULL;
  */
  I.resize(3, 3);
  r.resize(3, 3);
  Ibody.resize(3, 3);
  Iinv.resize(3, 3);
  IbodyInv.resize(3, 3);
  mass = 0;
  com = 0;
  I = 0;
  Q = 0;
  r = matrix(Q);
  Ibody = 0;
}

int allocCount = 0;

// deletes parts and joints attached to the link
/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
link::~link(void) {
  int i;

  for (i = 0; i < parts->n; i++) {
    getPart(i)->l = NULL;
    delete getPart(i);
  }

  for (i = 0; i < msegs->n; i++) {
    delete getModuleSegment(i);
  }
  delete msegs;

  /*
   * each part deletes the mpolys
  for (i = 0; i < mpolyList->n; i++) {
    delete getMPoly(i);
  }

  for (i = 0; i < lpolyList->n; i++) {
    delete getLowDetailMPoly(i);
  }
  */

  if (lpolyList) delete lpolyList;
  delete mpolyList;
  delete parts;
  delete joints;
  delete children;
}

//////////////////////////////////////////////////////////////////////
//
// link::addMPoly(mpoly *poly, int isLowDetail)
//   adds poly to mpolyList (if isLowDetail == 0) or lpolyList ( == 1)
//   NOTE: this function doesn't make a copy of poly
//
//////////////////////////////////////////////////////////////////////
int link::addMPoly(mpoly *mp, int isLowDetail) {
  /*
  Shape *s;
  Material mat;

  if (isLowDetail == 0 && !polys) polys = new MultiShape;
  else if (isLowDetail && !lowDetail) lowDetail = new MultiShape;

  // add polyhedron to polyhedron shape group
  mat.density = mp->density;
  s = mp->p->collect();
  s->set_material(mat);
  */

#ifdef DEBUG
  logPrintf("addMPoly: s = %p\n", s);
#endif
  if (isLowDetail) {
    /*lowDetail->add(*s);*/
    if (!lpolyList) lpolyList = new ptrList(10);
    lpolyList->addPtr(mp);
  } else {
    /*polys->add(*s);*/
    mpolyList->addPtr(mp);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// link::addMPoly(mpoly *poly, tmatrix &m, int isLowDetail)
//   transforms poly's coords by m and adds poly to
//   mpolyList (if isLowDetail == 0) or lpolyList ( == 1)
//   NOTE: this function doesn't make a copy of poly
//
//////////////////////////////////////////////////////////////////////
int link::addMPoly(mpoly *poly, const tmatrix &m, int isLowDetail) {
  int i;

  poly->transform(m);
#if 0
  // copy and transform vertices
  for (i = 0; i < poly->npts; i++) {
    poly->pts[i] = m*poly->pts[i];
  }
#endif
  addMPoly(poly, isLowDetail);

  return 1;
}

void link::createGeometryFromParts(void) {
  int i, j;
  int useLowDetail = 0;

  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);

    if (p->mpolys) {
      for (j = 0; j < p->mpolys->n; j++) {
	mpoly *mp = p->getMPoly(j);
	p->l->addMPoly(mp, p->toOrigin);
      }
    }

    // if any of the parts have a low-detail model, create one
    // for the entire link
    useLowDetail |= p->hasLowDetailModel;
  }

  if (useLowDetail) {
    for (i = 0; i < parts->n; i++) {
      part *p = getPart(i);

      if (p->hasLowDetailModel) {
	if (p->lowDetailMPolys) {
	  
	  // if lowDetailPolys is non-NULL, use the polyhedrons in it.  
	  // otherwise, the part doesn't appear in the low-detail model
	  // NOTE: the last argument of '1' means it's a low-detail poly
	  for (j = 0; j < p->lowDetailMPolys->n; j++) {
	    p->l->addMPoly(p->getLowDetailMPoly(j), p->toOrigin, 1);
	  }
	}

      } else {
	// no low-detail model, so use normal one.
	// note that each mpoly has already been transformed
	// to be in link coordinates (in the first loop in this
	// function)
	
	if (p->mpolys) {
	  for (j = 0; j < p->mpolys->n; j++) {
	    mpoly *mp = p->getMPoly(j);
	    p->l->addMPoly(mp, 1);
	  }
	}
      }
    }
  }
}

int link::processPolyGeometry(void) {
  /*
  if (!polys) {
    logError("link::processPolyGeometry");
    logPrintf("  Null polyhedron shape pointer\n");
    return 0;
  }
  if (!shape) {
    set_geometry(*polys);
  } 
  */

#if 0  
  clock_t start = clock();
  compute_inertials();
  clock_t end = clock();
  double time1 = (end-start)/(double)CLOCKS_PER_SEC;
  logPrintf("time1: %.6f\n", time1);
  logPrintf("mass: %.6f\n", mass);
  LPRINT_TRIPLE(com);
  LPRINT_MATRIX(Ibody);
  start = clock();
  end = clock();
  printf("time2: %.6f\n", (end-start)/(double)CLOCKS_PER_SEC);
#endif

  computeInertials();

  if (lpolyList) {
    for (int i = 0; i < lpolyList->n; i++) {
      mpoly *mp = getLowDetailMPoly(i);

      for (int j = 0; j < mp->nfaces; j++) {
	mp->faces[j].mp = mp;
      }
    }
  }

  return 1;
}

int computePolyGridSize(ptrList *mpolys,
			int ncells[2],
			triple &min, triple &max,
			double cellDim[2]) {
  int j;
  
  if (mpolys->n == 0) {
    bzero(ncells, 2*sizeof(int));
    min = 0;
    max = 0;
    cellDim[0] = cellDim[1] = 0;
    return 0;
  }

  for (j = 0; j < mpolys->n; j++) {
    mpoly *mp = (mpoly *)(mpolys->list[j]);

    if (j == 0) {
      min = mp->min;
      max = mp->max;
      continue;
    }

    if (mp->min(0) < min(0)) min(0) = mp->min(0);
    if (mp->min(1) < min(1)) min(1) = mp->min(1);
    if (mp->min(2) < min(2)) min(2) = mp->min(2);

    if (mp->max(0) > max(0)) max(0) = mp->max(0);
    if (mp->max(1) > max(1)) max(1) = mp->max(1);
    if (mp->max(2) > max(2)) max(2) = mp->max(2);
  }
  
  double area = (max(1)-min(1))*(max(0)-min(0));
  double cellDensity = linkNumCells/area;
  cellDensity = sqrt(cellDensity);
  ncells[0] = (int)((max(0)-min(0))*cellDensity);
  ncells[1] = (int)((max(1)-min(1))*cellDensity);
  //logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  if (ncells[0] < linkMinCells) ncells[0] = linkMinCells;
  if (ncells[1] < linkMinCells) ncells[1] = linkMinCells;
  cellDim[0] = (max(0)-min(0))/ncells[0];
  cellDim[1] = (max(1)-min(1))/ncells[1];
  //logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  //logPrintf("cellDim: %f %f\n", cellDim[0], cellDim[1]);

  return 1;
}

int intersectionCmpFunc(const void *pt1, const void *pt2) {
  const intersection **p1 = (const intersection **)pt1;
  const intersection **p2 = (const intersection **)pt2;

  if ((*p1)->z < (*p2)->z) return -1;
  else if ((*p1)->z > (*p2)->z) return 1;
  return 0;
}

int computeIntersections(ptrList *mpolyList, ptrList *intersections,
			 double x, double y) {
  int i, j;

  intersections->n = 0;

  // first, compute intersection of line through (x, y) and polyhedra
  // faces
  for (i = 0; i < mpolyList->n; i++) {
    int polyIntersections = 0;

    mpoly *mp = (mpoly *)(mpolyList->list[i]);
    if (/*x >= mp->min(0) &&*/ y >= mp->min(1) &&
	/*x < mp->max(0) &&*/ y < mp->max(1)) {
      for (j = 0; j < mp->nfaces; j++) {
	double z;
	polyhedronFace *f = &mp->faces[j];

	if (x >= f->min(0) && y >= f->min(1) &&
	    x < f->max(0) && y < f->max(1) && 
	    f->computeIntersection(x, y, &z)) {
	  intersection *i = newIntersection(x, y, z, mp);
	  intersections->addPtr(i);
	  polyIntersections++;
	}
      }
      if (polyIntersections & 1) {
	for (j = 0; j < polyIntersections; j++) {
	  intersection *ip = (intersection *)
	    (intersections->list[intersections->n - j - 1]);
	  delete ip;
	}
	intersections->n -= polyIntersections;
      }
    }
  }

  //logPrintf("  intersections: %d\n", myIntersections.n);

  if (intersections->n == 0) return 0;
  
  if ((intersections->n & 1) != 0) {
    logError("computeIntersections");
    logPrintf("odd number of intersections %d pt = (%.6f, %.6f)!\n",
	      intersections->n, x, y);
    return 0;
  }

  //
  // now sort the list according to increasing Z
  intersections->sort(intersectionCmpFunc);

  static ptrList insidePolys(20);
  int inside = 0;
  int numIntersections = intersections->n;

  insidePolys.n = 0;

  for (i = 0; i < intersections->n; i++) {
    intersection *ip = (intersection *)(intersections->list[i]);

    if (!inside) {
      // now inside; keep track of which poly we're in
      insidePolys.addPtr(ip->mp);
      inside = 1;
    } else {
      // already inside; need to se if we're inside *another* poly,
      // leaving a poly but still inside (e.g. overlapping polyhedra),
      // or leaving the last poly
      if (insidePolys.isPresent(ip->mp)) {
	// already inside ip->mp; we are leaving it now, 
	// so remove it from the lsit
	insidePolys.removePtr(ip->mp);
	if (insidePolys.n == 0) {
	  // that was the last poly; we're outside now
	  inside = 0;
	} else {
	  // still inside; this is an internal point, so remove it
	  deleteIntersection(ip);
	  numIntersections--;
	  intersections->list[i] = NULL;
	}
      } else {
	// entering another poly; don't need this point
	insidePolys.addPtr(ip->mp);
	intersections->list[i] = NULL;
	deleteIntersection(ip);
	numIntersections--;
      }
    }
  }

  j = 0;
  for (i = 0; j < numIntersections; i++) {
    if (intersections->list[i]) {
      if (j < i) {
	intersections->list[j] = intersections->list[i];
      }
      j++;
    }
  }
  intersections->n = numIntersections;
#if 0
  if (numIntersections == 0) {
    logError("computeIntersections");
    logPrintf("no intersections after sorting and fixing list!\n");
    return 0;
  }
#endif  
  if ((numIntersections & 1) != 0) {
    logError("computeIntersections");
    logPrintf("odd number of intersections %d after fixing list!\n",
	      intersections->n);
    return 0;
  }

  
  return 1;
}

int link::computeInertials(void) {
  int ncells[2];
  double cellDim[2], cellArea;
  triple min, max;
  double x, y;
  int xi, yi;
  triple pt;
  ptrList intersections(10);
  ptrList currentPolys(mpolyList->n);
  int i;

  bzero(Ibody.elem(), 9*sizeof(double));

  for (i = 0; i < numPolys(); i++) {
    getMPoly(i)->process();
  }

  computePolyGridSize(mpolyList, ncells, min, max, cellDim);
  cellArea = cellDim[0]*cellDim[1];
  
  x = min(0)+cellDim[0]/2;
  for (xi = 0; xi < ncells[0]; xi++, x += cellDim[0]) {
    y = min(1)+cellDim[1]/2;

    currentPolys.n = 0;
    for (i = 0; i < mpolyList->n; i++) {
      mpoly *mp = getMPoly(i);
      if (mp->max(0) <= x || mp->min(0) > x) continue;
      currentPolys.addPtr(mp);
    }

    for (yi = 0; yi < ncells[1]; yi++, y += cellDim[1]) {
      // compute intersections for (x, y), and integrate
      // inertial gunk inside poly
      //logPrintf("(%.3f %.3f)\n", x, y);
      if (computeIntersections(&currentPolys, &intersections, x, y)) { 
	// found some intersections; integrate interials between
	// intersections

	for (i = 0; i < intersections.n; ) {
	  intersection *i1 = (intersection *)(intersections.list[i++]);
	  intersection *i2 = (intersection *)(intersections.list[i++]);
	  /*
	  //logPrintf("  intersection: %.3f %.3f\n", i1->z, i2->z);
	  logPrintf("LINE: %.3f %.3f %.3f %.3f %.3f %.3f\n",
		    i1->x, i1->y, i1->z,
		    i2->x, i2->y, i2->z);
		    */

	  double mpl = cellArea * i1->mp->density;
	  double dz = (i2->z - i1->z)*mpl;
	  double dz2 = (sq(i2->z) - sq(i1->z))*mpl*0.5;
	  double dz3 = (pow(i2->z, 3) - pow(i1->z, 3))*mpl/3.0;
	  
	  mass += (i2->z - i1->z)*mpl;

	  com(0) += x*dz;
	  com(1) += y*dz;
	  com(2) += dz2;
	  
	  Ibody(0, 0) += dz*y*y + dz3;
	  Ibody(1, 1) += dz*x*x + dz3;
	  Ibody(2, 2) += (x*x + y*y)*dz;
	  
	  Ibody(0, 1) -= x*y*dz;
	  Ibody(0, 2) -= x*dz2;
	  Ibody(1, 2) -= y*dz2;

	  deleteIntersection(i1);
	  deleteIntersection(i2);
	}	  
      }
      intersections.clear();
    }
  }

  com /= mass;

  // whip out that Parallel Axis Theorem to fix things up now
  // that we know the com
  Ibody(0, 0) -= mass*(com(1)*com(1) + com(2)*com(2));
  Ibody(1, 1) -= mass*(com(0)*com(0) + com(2)*com(2));
  Ibody(2, 2) -= mass*(com(0)*com(0) + com(1)*com(1));

  Ibody(0, 1) += mass*com(0)*com(1);
  Ibody(0, 2) += mass*com(0)*com(2);
  Ibody(1, 2) += mass*com(1)*com(2);

  Ibody(1, 0) = Ibody(0, 1);
  Ibody(2, 0) = Ibody(0, 2);
  Ibody(2, 1) = Ibody(1, 2);

  if (!inverse(IbodyInv, Ibody)) {
    logError("couldn't invert Ibody in link::computeInertials.");
    LPRINT_MATRIX(Ibody);
    IbodyInv.makeIdentity();
    IbodyInv *= 1e6;
    if (mass < 1e-6) mass = 1e-6;
  }

  return 1;

}


vector *link::allocateStateVector(void) {
  return new vector(13);
}

void link::saveState(vector &state) {
  int i, k;

  i = 0;

  // save position
  for (k = 0; k < 3; k++) state(i++) = x(k);
  
  // save velocity
  for (k = 0; k < 3; k++) state(i++) = v(k);
  
  // save orientation
  state(i++) = Q.i;
  state(i++) = Q.j;
  state(i++) = Q.k;
  state(i++) = Q.r;
  
  // save angular velocity
  for (k = 0; k < 3; k++) state(i++) = omega(k);
}

void link::setState(const vector &state) {
  int i, k;

  i = 0;

  // set position
  for (k = 0; k < 3; k++) x(k) = state(i++);
  
  // set velocity
  for (k = 0; k < 3; k++) v(k) = state(i++);
  
  // set orientation
  Q.i = state(i++);
  Q.j = state(i++);
  Q.k = state(i++);
  Q.r = state(i++);
  
  // set angular velocity
  for (k = 0; k < 3; k++) omega(k) = state(i++);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void link::updateParentTransform(void) {
  int i;
  joint *j;

  if (!parent) { 
  } else {
    if (!parentJoint) {
      logWarning("link::updateParentTransform");
      logPrintf("  parentJoint not set.\n");
      fflush(stdout);
      for (i = 0; i < joints->n; i++) {
	j = getJoint(i);
	if (j->l[0] == parent) {
	  parentJoint = j;
	  break;
	} else if (j->l[1] == parent) {
	  logError("link::updateParentTransform");
	  logPrintf("  joint %d (%p) has links reversed (%d ->%d)\n",
		    j->idx, j, id, parent->id);
	  logPrintf("  (%p -> %p)\n", this, parent);
	  fflush(stdout);
	  exit(-1);
	}
      }
      if (!parentJoint) {
	logError("link::updateParentTransform");
	logPrintf("  couldn't find parentJoint for link %d (%p).\n", 
	       id, this);
	logPrintf("  parent = %d (%p)\n", parent->id, parent);
	fflush(stdout);
	exit(-1);
      }
    }
    toParent = parentJoint->bframe[0]*parentJoint->xform*
      tmatrix::inverse(parentJoint->bframe[1]); 
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void link::setOriginPose(tmatrix &t) {
  /*
  matrix m(3, 3);
  triple offset;

  offset(0) = t[0][3];
  offset(1) = t[1][3];
  offset(2) = t[2][3];
  copyRotationMatrix(m, t);
  quaternion temp = matrixToQuaternion(m);
  setOriginPose(temp, offset);
  */

  /*
  copyRotationMatrix(r, t);
  Q = matrixToQuaternion(r);
  */
  Q = t;
  r = t;
  x = r*com;
  x(0) += t(0, 3);
  x(1) += t(1, 3);
  x(2) += t(2, 3);
  computeWorldspaceInertia(r, I, Ibody);
  computeWorldspaceInertia(r, Iinv, IbodyInv);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void link::getOriginPose(tmatrix &t) {
  /*
  matrix m(Q);
  triple offset = x - m*com;
    
  matrixToTmatrix(t, m);
  */

  triple offset = x - r*com;
  composeTmatrix(t, r, offset);
  /*
  t = r;
  t[0][3] = offset(0);
  t[1][3] = offset(1);
  t[2][3] = offset(2);
  */
}

static inline unsigned long keyFromPart(part *p) {
  return ((unsigned long)p) >> 2;
}

void link::recursePartGraph(part *p, moduleSegment *ms, ptrHash *visited) { 
  if (!ms) {
    ms = new moduleSegment(p->mod);
    msegs->addPtr(ms);
  }

  for (int i = 0; i < p->connectors->n; i++) {
    connector *c = p->getConnector(i);


    connector *c2 = c->getOtherConnector();
    if (!c2) continue;

    part *p2 = c->getOtherPart();

    if (p2->mod != p->mod) {
      // connected to another module, so record this connection

      ms->connectors.addPtr(c);
      if (p2->l == this && !visited->addPtr(p2, keyFromPart(p2))) { 
	// only recurse to other part if it's part of this link and
	// we haven't visited it.
	recursePartGraph(p2, NULL, visited);
      }
    } else if (p2->l != this) {
      ms->connectors.addPtr(c);
    } else if (!visited->addPtr(p2, keyFromPart(p2))) {
      // connected to another part w/ same module & same link, so just recurse
      recursePartGraph(p2, ms, visited);
    }
  }
}

void link::groupModuleSegments(void) {
  ptrHash visited(7);

  visited.addPtr(getPart(0), keyFromPart(getPart(0)));
  recursePartGraph(getPart(0), NULL, &visited);

  for (int i = 0; i < msegs->n; i++) {
    moduleSegment *ms = getModuleSegment(i);

    for (int j = 0; j < ms->connectors.n; j++) {
      connector *c = ms->getConnector(j);
    }	
  }
  fflush(stdout);
}

int link::createEquations(void) {
  int retval = 1;

  *FS = (*vcDot * mass) - Fext;
  *NS = l1->I * (*omegaDotS) + inertialGunk - Next;
  
  for (i = 0; i < joints->n; i++) {
    retval &= getJoint(i)->createEquations();
  }

  if (!retval) {
    logError("link::createEquations");
    logPrintf("  joint::createEquations() failed\n");
  }

  return retval;
}

int link::setDynamicValues(void) {
  inertialGunk = omega ^ (I*omega);

  for (i = 0; i < joints->n; i++) {
    getJoint(i)->setDynamicValues();
  }
}

void link:addForce(const triple &f, const triple &pt) {
  Fext += f;
  Next += (pt - x) ^ f;
}

void link:addForce(const triple &f, const triple &n, const triple &pt) {
  Fext += f;
  Next += n + (pt - x) ^ f;
  
}

void link:addMoment(const triple &n) {
  Next += n;
}



