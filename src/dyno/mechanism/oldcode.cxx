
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

static intersection *newIntersection(double X, double Y, double Z, mpoly *MP) {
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

int computePolyGridSize(ptrList *mpolyList, int ncells[2], triple &min,
                        triple &max, double cellDim[2]) {
  int j;

  if (mpolyList->n == 0) {
    bzero(ncells, 2 * sizeof(int));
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

  double area = (max(1) - min(1)) * (max(0) - min(0));
  double cellDensity = linkNumCells / area;
  cellDensity = sqrt(cellDensity);
  ncells[0] = (int)((max(0) - min(0)) * cellDensity);
  ncells[1] = (int)((max(1) - min(1)) * cellDensity);
  // logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  if (ncells[0] < linkMinCells) ncells[0] = linkMinCells;
  if (ncells[1] < linkMinCells) ncells[1] = linkMinCells;
  cellDim[0] = (max(0) - min(0)) / ncells[0];
  cellDim[1] = (max(1) - min(1)) / ncells[1];
  // logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  // logPrintf("cellDim: %f %f\n", cellDim[0], cellDim[1]);

  return 1;
}

int intersectionCmpFunc(const void *pt1, const void *pt2) {
  const intersection **p1 = (const intersection **)pt1;
  const intersection **p2 = (const intersection **)pt2;

  if ((*p1)->z < (*p2)->z)
    return -1;
  else if ((*p1)->z > (*p2)->z)
    return 1;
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

        if (x >= f->min(0) && y >= f->min(1) && x < f->max(0) &&
            y < f->max(1) && f->computeIntersection(x, y, &z)) {
          intersection *i = newIntersection(x, y, z, mp);
          intersections->addPtr(i);
          polyIntersections++;
        }
      }
      if (polyIntersections & 1) {
        for (j = 0; j < polyIntersections; j++) {
          intersection *ip =
              (intersection *)(intersections->list[intersections->n - j - 1]);
          delete ip;
        }
        intersections->n -= polyIntersections;
      }
    }
  }

  // logPrintf("  intersections: %d\n", myIntersections.n);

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

  bzero(Ibody.elem(), 9 * sizeof(double));
  com = 0;
  mass = 0;

  computePolyGridSize(mpolyList, ncells, min, max, cellDim);
  cellArea = cellDim[0] * cellDim[1];

  x = min(0) + cellDim[0] / 2;
  for (xi = 0; xi < ncells[0]; xi++, x += cellDim[0]) {
    y = min(1) + cellDim[1] / 2;

    currentPolys.n = 0;
    for (i = 0; i < mpolyList->n; i++) {
      mpoly *mp = getMPoly(i);
      if (mp->max(0) <= x || mp->min(0) > x) continue;
      currentPolys.addPtr(mp);
    }

    for (yi = 0; yi < ncells[1]; yi++, y += cellDim[1]) {
      // compute intersections for (x, y), and integrate
      // inertial gunk inside poly
      // logPrintf("(%.3f %.3f)\n", x, y);
      if (computeIntersections(&currentPolys, &intersections, x, y)) {
        // found some intersections; integrate interials between
        // intersections

        for (i = 0; i < intersections.n;) {
          intersection *i1 = (intersection *)(intersections.list[i++]);
          intersection *i2 = (intersection *)(intersections.list[i++]);
          /*
          //logPrintf("  intersection: %.3f %.3f\n", i1->z, i2->z);
          logPrintf("LINE: %.3f %.3f %.3f %.3f %.3f %.3f\n",
                    i1->x, i1->y, i1->z,
                    i2->x, i2->y, i2->z);
                    */

          double mpl = cellArea * i1->mp->density;
          double dz = (i2->z - i1->z) * mpl;
          double dz2 = (sq(i2->z) - sq(i1->z)) * mpl * 0.5;
          double dz3 = (pow(i2->z, 3) - pow(i1->z, 3)) * mpl / 3.0;

          mass += (i2->z - i1->z) * mpl;

          com(0) += x * dz;
          com(1) += y * dz;
          com(2) += dz2;

          Ibody(0, 0) += dz * y * y + dz3;
          Ibody(1, 1) += dz * x * x + dz3;
          Ibody(2, 2) += (x * x + y * y) * dz;

          Ibody(0, 1) -= x * y * dz;
          Ibody(0, 2) -= x * dz2;
          Ibody(1, 2) -= y * dz2;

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
  Ibody(0, 0) -= mass * (com(1) * com(1) + com(2) * com(2));
  Ibody(1, 1) -= mass * (com(0) * com(0) + com(2) * com(2));
  Ibody(2, 2) -= mass * (com(0) * com(0) + com(1) * com(1));

  Ibody(0, 1) += mass * com(0) * com(1);
  Ibody(0, 2) += mass * com(0) * com(2);
  Ibody(1, 2) += mass * com(1) * com(2);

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

//////////////////////////////////////////////////////////////////////
//
//  int constraintSolver::computeForcesIter(ptrList *bconstraints,
//					    ptrList *uconstraints,
//					    const vector &TmV,
//					    int &appliedImpulse)
//  This is the older, (more) iterative version of computeForces()
//  that solves for forces one-at-a-time rather than simultaneously
//  See [1] for details.
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeForcesIter(ptrList *bconstraints,
                                        ptrList *uconstraints,
                                        const vector &TmV,
                                        int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(mech->systemDOFs);  // change to torque vector
  ptrList U(n);

reset:
  constraints.clear();
  C.clear();
  NC.clear();
  Cf.clear();
  NCf.clear();

  if (bconstraints) {
    for (i = 0; i < bconstraints->n; i++) {
      constraints.addPtr(bconstraints->list[i]);
    }
  }
  if (uconstraints) {
    for (i = 0; i < uconstraints->n; i++) {
      uconstraint *c = (uconstraint *)(uconstraints->list[i]);
      if (c->active) {
        constraints.addPtr(uconstraints->list[i]);
      }
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\n\n\n-----------computeForces: %d constraints---------\n",
              constraints.n);
  }

  if (constraints.n == 0) return 1;

  if (mech->tryFeatherstone) {
    if (!composeMatricesFeatherstone()) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeConstraintForces()");
        logPrintf("composeMatricesFeatherstone() failed.\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }
  } else {
    if (!composeMatrices(TmV)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeConstraintForces()");
        logPrintf("composeMatrices() failed.\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }
  }

  if (constraintApplyImpulses) {
    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    appliedImpulse = computeImpulse();
    if (appliedImpulse) {
      int retval = applyImpulse();
      if (retval == 2) {
        // impulse caused some constraints to deactivate (probably stiction
        // constraints); recompute matrices and everything
        appliedImpulse = 1;
        goto reset;
      } else if (retval == 1)
        appliedImpulse = 1;
    }
  }

  // look out, I actually use a GOTO below!
restart:

  ////////////////////////////////////////
  // compute corrective acceleration
  ////////////////////////////////////////
  vector cc(n);
  cc = 0;
  if (constraintUseCorrections) {
    for (i = 0; i < constraints.n; i++) {
      constraint *c = getConstraint(i);
      for (j = 0; j < c->dim(); j++) {
        if (c->correctDrift(j)) {
          doCorrections = 1;
          cc(c->findex + j) = c->computeCorrection(j, !ignored[c->findex + j]);
        }
      }
    }
  }

  ////////////////////////////////////////
  // compute initial forces for bilateral
  // constraints
  ////////////////////////////////////////
  if (bconstraints->n > 0) computeBilateralForces();

  bzero(ignored, n * sizeof(int));

  ////////////////////////////////////////
  // determine which frictional contacts
  // are sliding and place them in S
  ////////////////////////////////////////
  S.clear();
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      if (fc->sliding) {
        S.addInt(c->findex + 1);
        S.addInt(c->findex + 2);
      }
    }
  }

  if (constraintComputeForces) {
    ////////////////////////////////////////
    // compute constraint forces
    ////////////////////////////////////////
    int satisfied;
    int doFriction = 0;
    int normalSatisfied;
    int gaveUp;
    int hasFriction = 0;
    int firstTime = 1;

    do {
      satisfied = 1;
      normalSatisfied = 0;
      U.clear();
      gaveUp = 0;

      for (i = 0; i < constraints.n && U.n == 0; i++) {
        int addConstraint = 0;
        constraint *c = (constraint *)(constraints.list[i]);
        for (j = 0; j < c->dim(); j++) {
          if (c->isFrictional(j + c->findex)) {
            if (((frictionContact *)c)->sliding) continue;
            hasFriction = 1;
            if (!doFriction) continue;
            if (firstTime) addConstraint = 1;
          }
          if (firstTime && !doFriction) addConstraint = 1;
          if (addConstraint || !c->satisfied(a, f, j)) {
            if (verboseLevel >= SO_DEBUG) {
              logPrintf("constraint %d, (%s) dim %d (d = %d) not satisfied\n",
                        i, c->className(), j, j + c->findex);
              logPrintf("a(%d) = %g\n", j + c->findex, a(j + c->findex));
            }
            if (c->isFrictional(j + c->findex)) {
              // add both of c's frictional coords
              U.addInt(c->findex + 1);
              U.addInt(c->findex + 2);
            } else {
              if (firstTime && !c->isBilateral()) {
                // if c is bilateral, then it has already been added to C
                U.addInt(j + c->findex);
              }
            }
            int retval = driveToZero(U, gaveUp);
            if (retval == 0 || U.n > 0 || gaveUp)
              satisfied = 0;
            else if (retval == -1) {
              appliedImpulse = 1;
              if (verboseLevel >= SO_INFO) {
                logPrintf("restarting after impulse.\n");
              }
              goto restart;
            } else if (retval == -2) {
              appliedImpulse = 1;
              if (verboseLevel >= SO_INFO) {
                logPrintf("resetting after impulse.\n");
              }
              goto reset;
            }
          }
        }
      }
      firstTime = 0;
      if (satisfied) normalSatisfied = 1;

      if (normalSatisfied && hasFriction && !doFriction) {
        // satisfied normal conditions but haven't done friction yet;
        // add friction conditions and loop again
        satisfied = 0;
        doFriction = 1;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("normal conditions satisfied; adding friction\n");
        }
      }
    } while (!satisfied);
  }

  ////////////////////////////////////////
  // modify torque vector
  ////////////////////////////////////////
  if (!mech->tryFeatherstone) {
    dT = JcT * f;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("before:\n");
    PRINT_VECTOR((*mech->systemAcc));
    if (!mech->tryFeatherstone) {
      PRINT_VECTOR(dT);
    }
  }

  if (doCorrections) {
    // add in corrections
    if (doSVD(A, df, cc) != -1) {
      if (mech->tryFeatherstone) {
        f += df;
      } else {
        dT += JcT * df;
      }
    } else {
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("constraintSolver::computeForces");
        logPrintf("doSVD failed when solving for corrective forces\n");
        PRINT_MATRIX(A);
      }
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("with corrections:\n");
      PRINT_VECTOR(dT);
    }
  }
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(*mech->Minvs * dT);

  if (mech->tryFeatherstone) {
    mech->updateFeatherstone(f);
  } else {
    *mech->systemAcc += *mech->Minvs * dT;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("after adding dT\n");
    PRINT_VECTOR(*mech->systemAcc);
    a = Jc * (*mech->systemAcc) + bc;
    logPrintf("a: ");
    PRINT_VECTOR(a);
  }
  return 1;
}
