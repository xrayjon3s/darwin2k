
//////////////////////////////////////////////////////////////////////
// old inertial stuff
//////////////////////////////////////////////////////////////////////


#if OLD_LINK_INERTIALS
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

int computePolyGridSize(ptrList *mpolyList,
			int ncells[2],
			triple &min, triple &max,
			double cellDim[2]) {
  int j;
  
  if (mpolyList->n == 0) {
    bzero(ncells, 2*sizeof(int));
    min = 0;
    max = 0;
    cellDim[0] = cellDim[1] = 0;
    return 0;
  }

  for (j = 0; j < mpolyList->n; j++) {
    mpoly *mp = (mpoly *)(mpolyList->list[j]);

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

int link::computeIntersections(ptrList *mpolyList, ptrList *intersections,
			       double x, double y) {
  int i, j;

  intersections->n = 0;

  // first, compute intersection of line through (x, y) and polyhedra
  // faces
  for (i = 0; i < mpolyList->n; i++) {
    int polyIntersections = 0;

    mpoly *mp = (mpoly *)(mpolyList->list[i]);
    // note: already assured (by caller) that x is within range of mpoly
    if (y >= mp->min(1) && y < mp->max(1)) {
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
      // already inside; need to see if we're inside *another* poly,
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
  ptrList intersections(10);
  ptrList currentPolys(mpolyList->n);
  int i;

  bzero(Ibody.elem(), 9*sizeof(double));
  com = 0;
  mass = 0;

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
#endif

