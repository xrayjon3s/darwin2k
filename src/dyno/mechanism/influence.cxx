#include <dynoLocal.h>
#include <dynoInfluence.h>

DEFINE_CLASS_ID(dynoInfluence);
DEFINE_CLASS_ID(uniformField);
DEFINE_CLASS_ID(dampedSpring);
DEFINE_CLASS_ID(dofDampedSpring);
DEFINE_CLASS_ID(jointInfluence);
DEFINE_CLASS_ID(genericInfluence);
DEFINE_CLASS_ID(dofInfluence);
DEFINE_CLASS_ID(dynoLimiter);
DEFINE_CLASS_ID(dynoConstantLimiter);
DEFINE_CLASS_ID(compliantContactForce);

int dofInfluence::apply(void) {
  if (!Tcmd) {
    logError("dofInfluence::apply");
    logPrintf("  Tcmd is NULL.\n");
    return 0;
  }

  if (ds->getMode() == dynamicSystem::DYNAMIC) {
    if (Tcmd->size() != mech->T.size()) {
      logError("dofInfluence::apply");
      logPrintf("  mismatched sizes:  Tcmd = %d  mech->T = %d\n", Tcmd->size(),
                mech->T.size());
      return 0;
    }

    mech->T += *Tcmd;
  } else {
    if (Tcmd->size() != mech->acc.size()) {
      logError("dofInfluence::apply");
      logPrintf("  mismatched sizes:  Tcmd = %d  mech->T = %d\n", Tcmd->size(),
                mech->T.size());
      return 0;
    }
    mech->acc += *Tcmd;
  }

  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("dofInfluence: ");
    PRINT_VECTOR(*Tcmd);
  }
  return 1;
}

int dofDampedSpring::apply(void) {
  double p = setPoint - jt->pos(jdim);
  double v = -jt->vel(jdim);
  double f = ks * p + kd * v;
  jt->mech->T(jt->offset + jdim) += f;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dofDampedSpring: p = %.3f  v = %.3f  f = %.3f\n", p, v, f);
    PRINT_VECTOR(jt->mech->T);
  }
  return 1;
}

int uniformField::apply(void) {
  int i, j;

  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("  uniformField: applying ");
    PRINT_TRIPLE(acc);
  }
  for (i = 0; i < ds->numMechs(); i++) {
    mechanism *m = ds->getMech(i);

    for (j = 0; j < m->numLinks(); j++) {
      m->getLink(j)->addForce(acc * m->getLink(j)->mass);
    }
  }

  return 1;
}

dampedSpring::dampedSpring(link *L1, const triple &bodyPoint,
                           const triple &worldPt, double RestLength, part *P) {
  active = 1;
  l1 = L1;
  l2 = NULL;
  kp = 100;
  kv = 20;
  p1 = P;
  p2 = NULL;

  bodyPt1 = bodyPoint;
  bodyPt2 = worldPt;

  if (RestLength >= 0) {
    restLength = RestLength;
  } else {
    restLength = abs(worldPt - l1->T(bodyPt1));
  }
  lastForce = 0;
}

dampedSpring::dampedSpring(link *L1, const triple &bodyPoint1, link *L2,
                           const triple &bodyPoint2, double RestLength,
                           part *P1, part *P2) {
  active = 1;
  l1 = L1;
  l2 = L2;
  p1 = P1;
  p2 = P2;

  bodyPt1 = bodyPoint1;
  bodyPt2 = bodyPoint2;

  if (RestLength >= 0) {
    restLength = RestLength;
  } else {
    restLength = abs(l2->T(bodyPt2) - l1->T(bodyPt1));
  }
  lastForce = 0;
}

int dampedSpring::apply(void) {
  triple vec, rvel;
  triple worldPt1(l1->T(bodyPt1)), worldPt2;

  if (l2) {
    // force is btw two bodies
    worldPt2 = l2->T(bodyPt2);

    vec = worldPt2 - worldPt1;
    rvel = l2->Tdot(bodyPt2) - l1->Tdot(bodyPt1);
  } else {
    vec = bodyPt2 - worldPt1;
    rvel = -l1->Tdot(bodyPt1);
  }

  double dist = abs(vec);

  if (dist > 1e-9) {
    vec /= dist;
  } else {
    // singularity; use same vector as last force
    dist = abs(lastForce);
    if (dist > 1e-9) {
      vec = lastForce / dist;
    } else {
      // all right, i give up.  just pick something.
      vec = triple(1, 0, 0);
    }
    dist = 0;
  }

  lastForce = (kp * (dist - restLength) + kv * (rvel * vec)) * vec;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dampedSpring::apply");
    logPrintf("  dist: %.3f  restLength: %.3f\n", dist, restLength);
    PRINT_TRIPLE(vec);
    PRINT_TRIPLE(rvel);
    PRINT_TRIPLE(lastForce);
  }

  if (l2) {
    l1->addForce(lastForce, worldPt1, p1);
    l2->addForce(-lastForce, worldPt2, p2);
  } else {
    l1->addForce(lastForce, worldPt1, p1);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int compliantContactForce::apply(void)
//
//////////////////////////////////////////////////////////////////////

int compliantContactForce::apply(void) {
  triple pt2 = worldPt;
  triple t = l->T(bodyPt);

  if (l2) pt2 = l2->T(worldPt);

  double disp = (t - pt2) * n;
  double f = (-kp) * disp;
  // triple vc = l->Tdot(worldPt);
  triple vc = l->Tdot(bodyPt);
  if (l2) {
    vc -= l2->Tdot(worldPt);
  }
  double v = vc * n;
  triple vp = vc - v * n;
  double kvLim = v < 0 ? fabs(f) : 0.1 * fabs(f);
  triple fp = 0;

  if (kvLim > kv) kvLim = kv;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\ncompliantContactForce::apply() link %d:\n", l->idx);
    logPrintf("disp: %.3f  v: %.3f  f: %.3f kvLim: %.3f\n", disp, v, f, kvLim);
  }

  if (v > 0.002) {
    f -= kvLim;
  } else if (v < -0.002) {
    f += kvLim;
  }

  double vpMag = abs(vp);

  if (vpMag > vtol && f > 0) {
    // add frictional force
    fp = (-muD * fabs(f)) * vp / abs(vp);
  } else if (f > 0 && abs(vp) > 1e-5) {
    fp = -muS * (vpMag / vtol) * fabs(f) * vp / abs(vp);
  }

  l->addForce(f * n, p);
  l->addForce(fp, pt2, p);

  if (l2) {
    l2->addForce(-f * n, p);
    l2->addForce(-fp, pt2, p);
  }

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(t);
    PRINT_TRIPLE(pt2);
    logPrintf("disp: %.3f  v: %.3f  f: %.3f kvLim: %.3f kp: %.3f kv: %.3f\n",
              disp, v, f, kvLim, kp, kv);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(l->x);
    PRINT_TRIPLE(l->v);
    PRINT_TRIPLE(vc);
    PRINT_TRIPLE(v * n);
    PRINT_TRIPLE(vp);
    PRINT_TRIPLE(fp);
    PRINT_TRIPLE(l->getFext());
    PRINT_TRIPLE(l->getNext());
  }
  return 1;
}

int dynoConstantLimiter::limitForces(void) {
  int i;

  for (i = 0; i < mech->T.size(); i++) {
    if (mech->T(i) > maxPosForce(i))
      mech->T(i) = maxPosForce(i);
    else if (mech->T(i) < maxNegForce(i))
      mech->T(i) = maxNegForce(i);
  }
  return 1;
}

int jointInfluence::apply(void) {
  double f;

  f = (*func)(this, userData);

  jt->mech->T(jt->offset + jdim) += f;

  return 1;
}

int genericInfluence::apply(void) { return (*func)(this, userData); }
