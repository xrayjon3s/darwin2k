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

#include <dynoLocal.h>

#include <dynoSvals.h>
#include <dynoSvOps.h>

void setflags(char *flags, int n) {
  for (int i = 0; i < n; i++) flags[i] = 1;
}

svScalar::svScalar(int N) {
  max = n = N; 
  if (n > 0) {
    v = new double[N]; 
    flags = new char [N];
    bzero(v, n*sizeof(double));
    bzero(flags, n*sizeof(char));
    //setflags(flags, n);
    myMem = 1;
  } else {
    v = NULL;
    flags = NULL;
    myMem = 0;
  }
}

svScalar::~svScalar(void) {
  if (myMem) {
    if (v) delete [] v;
  }
  n = -1;
  v = NULL;
}

void svScalar::printVal(void) {
  if (v) {
    logPrintf("[ ");
    for (int i = 0; i < n; i++) {
      logPrintf("%g ", v[i]);
    }
    logPrintf("]");
  } else logPrintf("(nil)");
}

double svScalar::collapse(vector &acc, int addConst) {
  int i;

  if (n == 0) return 0;
  if (!flags) {
    logPrintf("<uninitialized svScalar");
    printName();
    logPrintf(">\n");
    return 0;
  }
  
  double sum = (flags[0] && addConst) ? v[0] : 0;
  for (i = 1; i <= n; i++) {
    if (flags[i]) sum += acc(i-1)*v[i];
  }

  return sum;
}

int svScalar::resize(int newSize) {
  int retval = 0;

  if (newSize > max) {
    if (myMem) {
      double *newV = new double[newSize];
      bzero(newV, newSize*sizeof(double));
      if (v) {
	bcopy(v, newV, n*sizeof(double));
	delete [] v;
      }
      v = newV;
      
      char *newFlags = new char[newSize];
      bzero(newFlags, newSize*sizeof(char));
      if (flags) {
	bcopy(flags, newFlags, n*sizeof(char));
	delete [] flags;
      }
      flags = newFlags;
      
      retval = 1;  // since we changed our array pointers
    }
    max = newSize;
  }
  
  n = newSize;

  return retval;
}

svTriple::svTriple(int N) {
  max = n = N;
  if (n > 0) {
    v[0] = new double[3*n];
    v[1] = v[0]+n;
    v[2] = v[1]+n;
    flags = new char[n];
    clear();
    //setflags(flags, n);
    myMem = 1;
  } else {
    v[0] = v[1] = v[2] = NULL;
    flags = NULL;
    n = 0;
    myMem = 0;
  }
}

svTriple::~svTriple(void) {
  if (myMem && n > 0) {
    delete [] v[0];  // other v's are pointers into same mem
  }
  n = -1;
}

int svTriple::resize(int newSize) {
  int retval = 0;

  if (newSize > max) {
    if (myMem) {
      // need to reallocate arrays
      double *newV = new double[newSize*3];
      bzero(newV, 3*newSize*sizeof(double));
      if (v[0]) {
	bcopy(v[0], newV, n*sizeof(double));
	bcopy(v[1], newV+newSize, n*sizeof(double));
	bcopy(v[2], newV+newSize*2, n*sizeof(double));
	delete [] v[0];
      }
      v[0] = newV;
      v[1] = v[0]+newSize;
      v[2] = v[1]+newSize;

      char *newFlags = new char[newSize];
      bzero(newFlags, newSize*sizeof(char));
      if (flags) {
	bcopy(flags, newFlags, n*sizeof(char)); 
	delete [] flags;
      }
      flags = newFlags;
      
      retval = 1;  // since we changed array pointers
    }
    max = newSize;
  }
  
  n = newSize;

  return retval;
}

void svTriple::set(const triple &t) {
  bzero(v[0], max*3*sizeof(double));
  v[0][0] = t(0);
  v[1][0] = t(1);
  v[2][0] = t(2);
  bzero(flags, n*sizeof(char));
  flags[0] = 1;
}

void svTriple::clear(void) {
  bzero(v[0], max*3*sizeof(double)); 
  bzero(flags, max*sizeof(char));
}

void svTriple::printVal(void) {
  logPrintf("<");
  for (int j = 0; j < 3; j++) {
    logPrintf(" [ ");
    if (v[j]) {
      for (int i = 0; i < n; i++) {
	logPrintf("%g ", v[j][i]);
      }
    } else logPrintf("(nil)");
    logPrintf("]");
    if (j < 2) logPrintf(",  ");
  }
  logPrintf(">"); 
}

triple svTriple::collapse(vector &acc, int addConst) {
  int i;

  if (n == 0) return triple(0);
  triple sum = 0;
  
  if (!flags) {
    logPrintf("<uninitialized svTriple");
    printName();
    logPrintf(">\n"); 
    return 0;
  }
  
  if (flags[0] && addConst) sum = triple(v[0][0], v[1][0], v[2][0]);

  for (i = 1; i < n; i++) {
    if (flags[i]) {
      sum(0) += acc(i-1)*v[0][i];
      sum(1) += acc(i-1)*v[1][i];
      sum(2) += acc(i-1)*v[2][i];
    }
  }

  return sum;
}




//////////////////////////////////////////////////////////////////////
//  derived svTriple & svScalar classes
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
//  svScalarResult
//
//////////////////////////////////////////////////////////////////////
int svScalarResult::resize(int newSize) {
  int retval = 0;

  if (s) {
    svScalar *stemp = (svScalar *)s;
    if (s->n != newSize) s->resize(newSize);
    if (stemp->v != v) {
      // s's pointers changed
      v = stemp->v;
      flags = stemp->flags;
      retval = 1; // since our pointers changed
    }
    max = s->max; n = s->n; 
  }

  return retval;
}

void svScalarResult::printExpr(void) {
  if (s) {
    if (s->name) s->printName();
    else s->printExpr();
  } else logPrintf(" (nil)\n");
}

//////////////////////////////////////////////////////////////////////
//
//  svTripleResult
//
//////////////////////////////////////////////////////////////////////

int svTripleResult::set(svTriple *other) {
  // first, unset the current value by setting s to NULL and
  // removing references in pointer list
  if (s) {
    s->unref();
    s = NULL;
  } else if (p) {
    for (int i = 0; i < p->n; i++) {
      svAtom *stemp = (svAtom *)(p->list[i]);
      stemp->unref();  
    }
    delete p;
    p = NULL;
  }

  if (myMem) {
    // currently using own memory; must delete it now since we'll
    // just point to other's memory in the future
    if (flags) delete [] flags;
    if (v[0]) delete [] v[0];   // other v's are pointers into same mem
    v[0] = v[1] = v[2] = NULL;
    flags = NULL;
    myMem = 0;
  }

  if (other) {
    // using other's memory
    myMem = 0;                  
    s = other; s->ref();         
    // change pointers for v and flags to point to other
    v[0] = other->v[0]; v[1] = other->v[1]; v[2] = other->v[2];
    flags = other->flags;
    setDirtyFlag2(this, s, 1);
    sign = 1;
  } else /* other == NULL && myMem == 0 */ {
    // in this case, v[] and flags[] pointed to another s-val's data,
    // so we want to create flags[] for this and remove pointers to v[]
    flags = new char[n];
    bzero(flags, n*sizeof(char)); 
    v[0] = new double[3*n*sizeof(double)];
    v[1] = v[0]+n;
    v[2] = v[1]+n;
    myMem = 1;
    max = n;
    bzero(v[0], 3*n*sizeof(double));
  }
  dirty = 1;
    
  return 1;
}

svTripleResult &svTripleResult::operator=(svTripleResult &other) {
  if (s) {
    logPrintf("warning: svTripleResult::operator=(): ");
    printName();
    logPrintf("->s has already been set.\n");
  }
  set(&other);

  return *this;
}

svTripleResult &svTripleResult::operator=(svTriple &other) {
  if (s) {
    logPrintf("warning: svTripleResult::operator=(): ");
    printName();
    logPrintf("->s has already been set.\n");
  }
  set(&other);
#if 0
  {
    s->unref();
    if (myMem) {
      if (flags) delete [] flags;
      if (v[0]) delete [] v[0]; 
      v[0] = v[1] = v[2] = NULL;
      flags = NULL;
      if (p) {
	p->clear();
	signs->clear();
      }
      myMem = 0;
    }
  }

  s = &other; s->ref();
  v[0] = other.v[0]; v[1] = other.v[1]; v[2] = other.v[2];
  flags = other.flags;
  myMem = 0;
  sign = 1;
#endif
  return *this;
}

int svTripleResult::updateFlags(void) {
  int retval = 1;

  if (svalVerboseLevel >= SO_DEBUG) {
    printName();
    logPrintf("::updateFlags: dirty = %d\n", dirty);
  }
  if (!dirty) return 1;

  dirty = 0;
  if (s) {
    if (svalVerboseLevel >= SO_DEBUG) {
      logPrintf("  %d s = ", s->dirty);
      s->printName();
    }

    if (s->dirty) retval = s->updateFlags(); 
    if (!myMem) {
      svTriple *st = (svTriple *)s;

      // we should re-set v[] and flags, since s may have changed
      v[0] = st->v[0]; v[1] = st->v[1]; v[2] = st->v[2];
      flags = s->flags;
    } else copyFlags(s);
  } else if (p) {
    // clear flags
    bzero(flags, n*sizeof(char)); 

    for (int i = 0; i < p->n; i++) {
      // update each child svTriple's flags and union its flags
      svTriple *sv = (svTriple *)(p->list[i]);
      if (svalVerboseLevel >= SO_DEBUG) {
	logPrintf("  %d sv = ", sv->dirty);
	sv->printName();
      }
      if (sv->dirty) retval &= sv->updateFlags();
      unionFlags(sv);
    }
  } else {
    if (svalVerboseLevel >= SO_DEBUG) logPrintf("  -- no children\n");
    if (!flags) flags = new char[n];
    bzero(flags, n*sizeof(char)); 
    myMem = 1;
  }
  return retval;
}

void svTripleResult::eval(int onlyConst) { 
  if (p) {
    // need to sum up v[] from each svTriple in p->list[]
    int i;

    if (onlyConst) {
      v[0][0] = v[1][0] = v[2][0] = 0;
      for (i = 0; i < p->n; i++) {
	svTriple *child = (svTriple *)(p->list[i]);
	if (!child->flags) continue;
	if (child->dirty) child->eval(onlyConst);
	
	if (child->flags[0]) {
	  if (signs->list[i]) {
	    v[0][0] += child->v[0][0];
	    v[1][0] += child->v[1][0];
	    v[2][0] += child->v[2][0];
	  } else {
	    v[0][0] -= child->v[0][0];
	    v[1][0] -= child->v[1][0];
	    v[2][0] -= child->v[2][0];
	  }
	}
      }
    } else {
      if (n < max>>1) {
	// do separate bzeros
	bzero(v[0], n*sizeof(double)); 
	bzero(v[1], n*sizeof(double)); 
	bzero(v[2], n*sizeof(double)); 
      } else {
	// just do one big one
	bzero(v[0], 3*max*sizeof(double)); 
      }
      
      for (i = 0; i < p->n; i++) {
	svTriple *child = (svTriple *)(p->list[i]);
	if (!child->flags) continue;
	if (child->dirty) child->eval(onlyConst);
	
	for (int j = 0; j < n; j++) {
	  if (child->flags[j]) {
	    if (signs->list[i]) {
	      v[0][j] += child->v[0][j];
	      v[1][j] += child->v[1][j];
	      v[2][j] += child->v[2][j];
	    } else {
	      v[0][j] -= child->v[0][j];
	      v[1][j] -= child->v[1][j];
	      v[2][j] -= child->v[2][j];
	    }
	  }
	}
      }
    }
  } else if (s) {
    // s's storage is being used
    if (s->dirty) s->eval(onlyConst);
  } else {
    // nothing has been assigned to *this, so we need to zero v[]
    if (!myMem) {
      // haven't allocated memory yet
      if (!v[0]) v[0] = new double[3*n];
      if (!v[1]) v[1] = v[0]+n;
      if (!v[2]) v[2] = v[1]+n;
      if (!flags) flags = new char[n];
      myMem = 1;
      max = n;

      if (onlyConst) {
	v[0][0] = v[1][0] = v[2][0] = 0;
	flags[0] = 0;
      } else {
	// zero the memory
	bzero(v[0], 3*n*sizeof(double)); 
	bzero(flags, n*sizeof(char)); 
	//setflags(flags, n);
      }
    }
  }
  dirty = 0; 
}

svTripleResult &svTripleResult::operator+=(svTriple &other) {
  if (!s && !p) {
    s = &other; s->ref();
    v[0] = other.v[0]; v[1] = other.v[1]; v[2] = other.v[2];
    flags = other.flags;
    sign = 1;
    myMem = 0;
  } else {
    if (!p) {
      // need to allocate list for multiple children

      p = new ptrList(3);
      signs = new ptrList(3);

      if (!myMem) {
	// v[] just pointed to s.v, so we need to allocate a local copy
	v[0] = new double[n*3];
	v[1] = v[0]+n;
	v[2] = v[1]+n;
	flags = new char[n];
	bzero(flags, n*sizeof(char)); 
	max = n;
	myMem = 1; 
	copyFlags(s);
	p->addPtr(s); 
	signs->addPtr((void *)sign);
	s = NULL;
      } else {
	logPrintf("svTripleResult::operator +=: [%s]\n", name);
	logPrintf("  (trying to add %s\n", other.name);
	logPrintf("p was null, but myMem was %d\n", myMem);
	logPrintf("  flags: %p  v[0]: %p  s: %p\n", flags, v[0], s);
      }
    }
    if (!flags) {
      logPrintf("svTripleResult::operator +=: [%s]\n", name);
      logPrintf("p is non-null, but no flags!\n");
      logPrintf("  myMem: %d\n", myMem);
    }
    p->addPtr(&other);
    signs->addPtr((void *)1);
    other.ref();
    unionFlags(&other);
  }
  return *this;
}

svTripleResult &svTripleResult::operator-=(svTriple &other) {
  if (!p) {
    // need to allocate list for multiple children
    
    p = new ptrList(3);
    signs = new ptrList(3);
  
    if (!myMem) {
      // v[] just pointed to s.v, so we need to allocate a local copy
      v[0] = new double[n*3];
      v[1] = v[0]+n;
      v[2] = v[1]+n;
      bzero(v[0], 3*n*sizeof(double));
      max = n;
      flags = new char[n];
      bzero(flags, n*sizeof(char)); 
      myMem = 1; 
      if (s) {
	copyFlags(s);
	p->addPtr(s); 
	signs->addPtr((void *)sign);
	s = NULL;
      }
    } else {
      logPrintf("svTripleResult::operator -=: [%s]\n", name);
      logPrintf("  (trying to subtract %s\n", other.name);
      logPrintf("p was null, but myMem was %d\n", myMem);
      logPrintf("  flags: %p  v[0]: %p  s: %p\n", flags, v[0], s);
    }
  }

  if (!flags) {
    logPrintf("svTripleResult::operator +=: [%s]\n", name);
    logPrintf("p is non-null, but no flags!\n");
    logPrintf("  myMem: %d\n", myMem);
  }
  p->addPtr(&other);
  signs->addPtr(0);
  other.ref();
  unionFlags(&other);
  return *this;
}

int svTripleResult::removeTerm(svTriple &other) {
  if (p) {
    int origSize = p->n;

    for (int i = 0; i < p->n; i++) {
      svTriple *stemp = (svTriple *)(p->list[i]);
      if (stemp == &other) {
	p->removePtr(i);
	signs->removePtr(i);
	i--;
	stemp->unref();
      }
    }
    if (p->n == origSize) {
      logWarning("svTripleResult::removeTerm");
      logPrintf("couldn't find svTriple %p in list of terms", &other);
      logPrintf("term being removed:\n");
      other.print();
      logPrintf("svTripleResult:\n");
      print();
      return 0;
    }
  } else {
    if (s == &other) {
      s = NULL;
      sign = 1;
      v[0] = v[1] = v[2] = NULL;
      flags = NULL;
    } else {
      logWarning("svTripleResult::removeTerm");
      logPrintf("s (%p) != svTriple %p", &other);
      logPrintf("term being removed:\n");
      other.print();
      logPrintf("svTripleResult:\n");
      print();
      return 0;
    }
  }
  dirty = 1;

  return 1;
}

void svTripleResult::removeAll(void) {
  if (p) {
    for (int i = 0; i < p->n; i++) {
      svTriple *stemp = (svTriple *)(p->list[i]);
      stemp->unref();
    }
    p->clear();
    signs->clear();
    // don't delete p, v, flags, or signs; chances are we'll need them again
  } else if (s) {
    s->unref();
    s = NULL;
    sign = 1;
    if (!myMem) {
      v[0] = v[1] = v[2] = NULL;
      flags = NULL;
    }
  }
  dirty = 1; 
}

void svTripleResult::setDirtyFlag(void) { 
  if (p) {
    for (int i = 0; i < p->n; i++) {
      svAtom *stemp = (svAtom *)(p->list[i]);
      if (!stemp->dirty) setDirtyFlag2(this, stemp, 1);
    }
  } else if (s) {
    if (!s->dirty) setDirtyFlag2(this, s, 1);
  } 
  dirty = 1;
}

int svTripleResult::resize(int newSize) {
  int retval = 0;

  if (p) {
    for (int i = 0; i < p->n; i++) {
      svAtom *stemp = (svAtom *)(p->list[i]);
      if (stemp && stemp->n != newSize) stemp->resize(newSize);
    }
  } else if (s) {
    svTriple *stemp = (svTriple *)s;
    if (s->n != newSize) {
      // need to resize s
      if (stemp->resize(newSize) || (!myMem && v[0] != stemp->v[0])) {
	// fix pointers since s has reallocated arrays
	flags = stemp->flags;
	v[0] = stemp->v[0];
	v[1] = stemp->v[1];
	v[2] = stemp->v[2];
	retval = 1;  // since our pointers changed
      }
    } else if (stemp->v[0] != v[0] && !myMem) {
      // fix up pointers
      v[0] = stemp->v[0];
      v[1] = stemp->v[1];
      v[2] = stemp->v[2];
      flags = stemp->flags;
      retval = 1;
    }
  }
  
  retval |= svTriple::resize(newSize);

  return retval;
}

void svTripleResult::printExpr(void) {
  if (p) {
    for (int i = 0; i < p->n; i++) {
      if (i > 0) logPrintf("  %c ", signs->list[i] ? '+' : '-');
      else if (!signs->list[0]) logPrintf("  -");
      svAtom *stemp = (svAtom *)(p->list[i]);
      if (stemp->name) stemp->printName();
      else stemp->printExpr();
      logPrintf("\n");
    }
  } else if (s) {
    if (s->name) s->printName();
    else s->printExpr();
    logPrintf("\n");
  } else logPrintf(" (nil)\n");
}

svTripleResult::~svTripleResult(void) {
  if (p) {
    if (s) {
      logError("svTripleResult::~svTripleResult");
      logPrintf("  p and s are both set!  s = %p (%s)\n", s, s->name);
    }

    for (int i = 0; i < p->n; i++) {
      svAtom *stemp = (svAtom *)(p->list[i]);
      if (stemp->refCnt <= 0) {
	logError("svTripleResult::~svTripleResult");
	logPrintf("  child %d (%s)->refCnt is already <= 0! %d\n",
		  i, stemp->name, stemp->refCnt);
      }
#if DYNO_SVAL_DEBUG
      logPrintf("svTripleResult: ");
      if (name) logPrintf("%d %s ", i, name);
      else logPrintf("%d %p ", i, this);
      logPrintf("unref'ing %s\n", stemp->name ?
	     stemp->name : "<no name>");
      fflush(logFP);
#endif
      stemp->unref();  
    }
    delete p;
    delete signs;

  } 
  // if s != nil, it will get unref'd by ~svTripleOp
  // ~svTripleOp will also take care of v[] 
}


void svScalarAddition::eval(int onlyConst) {
  double *v2 = ((svScalar *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  if (sign) {
    if (flags[0]) v[0] = v2[0] + *d;
    if (!onlyConst) bcopy(v2+1, v+1, (n-1)*sizeof(double));
  } else {
    if (flags[0]) v[0] = -v2[0] + *d;
    if (!onlyConst) {
      for (int i = 1; i < n+1; i++) {
	v[i] = -v2[i];
      }
    }
  }
  dirty = 0;
}

void svScalarAddition::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" + %g)", *d);
}

void svScalarAddition2::eval(int onlyConst) {
  //  checkFlags();
  double *vs1 = ((svScalar *)s)->v;
  double *vs2 = s2->v;
  int i;
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);
  if (s2->dirty) s2->eval(onlyConst);

  for (i = 0; i < N; i++) {
    if (flags[i]) v[i] = vs1[i] + vs2[i];
  }
  dirty = 0;
}

void svScalarAddition2::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" + ");
  if (s2->name) s2->printName();
  else s2->printExpr();
  logPrintf(")");
}

void svScalarMultiplication::eval(int onlyConst) {
  //  checkFlags();
  double *v2 = ((svScalar *)s)->v;
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);
  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[i] = v2[i] * (*d);
    }
  }
  dirty = 0;
}

void svScalarMultiplication::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" * %g)", *d);
}

void svDotProduct::eval(int onlyConst) {
  //  checkFlags();
  if (s->dirty) s->eval(onlyConst);
  int N = onlyConst ? 1 : n;

  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[i] = ((svTriple *)s)->v[0][i] * (*t)(0) +
	((svTriple *)s)->v[1][i] * (*t)(1) +
	((svTriple *)s)->v[2][i] * (*t)(2);
    } else v[i] = 0;
  }

  dirty = 0;
}

void svMultOp1::eval(int onlyConst) {
  //  checkFlags();
  if (s->dirty) s->eval(onlyConst);
  int N = onlyConst ? 1 : n;

  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = ((svTriple *)s)->v[0][i] * (*d);
      v[1][i] = ((svTriple *)s)->v[1][i] * (*d);
      v[2][i] = ((svTriple *)s)->v[2][i] * (*d);
    }
  }

  dirty = 0;
}

void svMultOp2::eval(int onlyConst) {
  //  checkFlags();
  if (s->dirty) s->eval(onlyConst);
  int N = onlyConst ? 1 : n;

  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = ((svScalar *)s)->v[i] * (*t)(0);
      v[1][i] = ((svScalar *)s)->v[i] * (*t)(1);
      v[2][i] = ((svScalar *)s)->v[i] * (*t)(2);
    }
  }

  dirty = 0;
}

void svDivOp::eval(int onlyConst) {
  //  checkFlags();
  double inv = 1.0/(*d);
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);

  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = ((svTriple *)s)->v[0][i] * inv;
      v[1][i] = ((svTriple *)s)->v[1][i] * inv;
      v[2][i] = ((svTriple *)s)->v[2][i] * inv;
    }
  }

  dirty = 0;
}

void svTripleCP::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);
  
  for (i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = v2[1][i]*(*t)(2) - (*t)(1)*v2[2][i];
      v[1][i] = v2[2][i]*(*t)(0) - (*t)(2)*v2[0][i];
      v[2][i] = v2[0][i]*(*t)(1) - (*t)(0)*v2[1][i];
    }
  }
  dirty = 0;
}

void svTripleRevCP::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  int N = onlyConst ? 1 : n;
  
  for (i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = v2[2][i]*(*t)(1) - (*t)(2)*v2[1][i];
      v[1][i] = v2[0][i]*(*t)(2) - (*t)(0)*v2[2][i];
      v[2][i] = v2[1][i]*(*t)(0) - (*t)(1)*v2[0][i];
    }
  }
  
  dirty = 0;
}

void svTripleAdd::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  
  if (flags[0]) {
    v[0][0] = v2[0][0] + (*t)(0);
    v[1][0] = v2[1][0] + (*t)(1);
    v[2][0] = v2[2][0] + (*t)(2);
  } else {
    v[0][0] = (*t)(0);
    v[1][0] = (*t)(1);
    v[2][0] = (*t)(2);
  }
  
  if (!onlyConst) {
    for (i = 1; i < n; i++) {
      if (flags[i]) {
	v[0][i] = v2[0][i];
	v[1][i] = v2[1][i];
	v[2][i] = v2[2][i];
      }
    }
  }
  
  dirty = 0;
}

void svTripleSub::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  
  if (flags[0]) {
    v[0][0] = v2[0][0] - (*t)(0);
    v[1][0] = v2[1][0] - (*t)(1);
    v[2][0] = v2[2][0] - (*t)(2);
  } else {
    v[0][0] = -(*t)(0);
    v[1][0] = -(*t)(1);
    v[2][0] = -(*t)(2);
  }
  
  if (!onlyConst) {
    for (i = 1; i < n; i++) {
      if (flags[i]) {
	v[0][i] = v2[0][i];
	v[1][i] = v2[1][i];
      v[2][i] = v2[2][i];
      }
    }
  }
  dirty = 0;
}

void svTripleRevSub::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  
  if (flags[0]) {
    v[0][0] = (*t)(0) - v2[0][0];
    v[1][0] = (*t)(1) - v2[1][0];
    v[2][0] = (*t)(2) - v2[2][0];
  } else {
    v[0][0] = (*t)(0);
    v[1][0] = (*t)(1);
    v[2][0] = (*t)(2);
  }
  
  if (!onlyConst) {
    for (i = 1; i < n; i++) {
      if (flags[i]) {
	v[0][i] = -v2[0][i];
	v[1][i] = -v2[1][i];
	v[2][i] = -v2[2][i];
      }
    }
  }

  dirty = 0;
}

void svTripleBinOp2::computeFlags(void) {
  bzero(flags, n*sizeof(char));
  for (int i = 0; i < n; i++) {
    if (s->flags && s->flags[i]) flags[i] = 1;
    if (s2->flags && s2->flags[i]) flags[i] = 1;
  }
}

void svTripleBinOp2::eval(int onlyConst) {
  //  checkFlags();
  double **vs1 = ((svTriple *)s)->v;
  double **vs2 = s2->v;
  int i;

  if (s->dirty) s->eval(onlyConst);
  if (s2->dirty) s2->eval(onlyConst);

  if (s->flags && s2->flags) {
    int N = onlyConst ? 1 : n;
    if (op == SV_ADD) {
      for (i = 0; i < N; i++) {
	if (flags[i]) {
	  v[0][i] = vs1[0][i] + vs2[0][i];
	  v[1][i] = vs1[1][i] + vs2[1][i]; 
	  v[2][i] = vs1[2][i] + vs2[2][i]; 
	}
      }
    } else {
      for (i = 0; i < N; i++) {
	if (flags[i]) {
	  v[0][i] = vs1[0][i] - vs2[0][i];
	  v[1][i] = vs1[1][i] - vs2[1][i]; 
	  v[2][i] = vs1[2][i] - vs2[2][i]; 
	}
      }
    }
  } else if (s->flags) {
    // only s has data
    if (onlyConst) {
      v[0][0] = vs1[0][0];
      v[1][0] = vs1[1][0];
      v[2][0] = vs1[2][0];
    } else {
      bcopy(vs1[0], v[0], n*sizeof(double));
      bcopy(vs1[1], v[1], n*sizeof(double));
      bcopy(vs1[2], v[2], n*sizeof(double));
    }
  } else if (s2->flags) {
    if (op == SV_ADD) {
      if (onlyConst) {
	v[0][0] = vs2[0][0];
	v[1][0] = vs2[1][0];
	v[2][0] = vs2[2][0];
      } else {
	bcopy(vs2[0], v[0], n*sizeof(double));
	bcopy(vs2[1], v[1], n*sizeof(double));
	bcopy(vs2[2], v[2], n*sizeof(double));
      }
    } else {
      int N = onlyConst ? 1 : n;
      for (i = 0; i < N; i++) {
	if (flags[i]) {
	  v[0][i] = -vs2[0][i];
	  v[1][i] = -vs2[1][i]; 
	  v[2][i] = -vs2[2][i]; 
	}
      }
    }
  }
  dirty = 0;
}

void svTripleMatrixMult::eval(int onlyConst) {
  double *d = m->elem();
  double **sv = ((svTriple *)s)->v;
  int N = onlyConst ? 1 : n;
  //  checkFlags();

  if (s->dirty) s->eval(onlyConst);
  
  for (int i = 0; i < N; i++) {
    if (flags[i]) {
      v[0][i] = d[0]*sv[0][i] + d[1]*sv[1][i] + d[2]*sv[2][i];
      v[1][i] = d[3]*sv[0][i] + d[4]*sv[1][i] + d[5]*sv[2][i];
      v[2][i] = d[6]*sv[0][i] + d[7]*sv[1][i] + d[8]*sv[2][i];
    } 
  }
  dirty = 0;
}    

void svDotProduct::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" . <%g %g %g>)", (*t)(0), (*t)(1), (*t)(2));
}

void svMultOp1::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" * %g)", *d);
}

void svMultOp2::printExpr(void) {
  logPrintf("(");
  logPrintf("(<%g %g %g> * ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(")");
}

void svDivOp::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" / %g)", *d);
}

void svTripleCP::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" x <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleRevCP::printExpr(void) {
  logPrintf("(");
  logPrintf("<%g %g %g> x ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(")");
}

void svTripleAdd::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" + <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleSub::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" - <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleRevSub::printExpr(void) {
  logPrintf("(");
  logPrintf("<%g %g %g> - ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(")");
}

void svTripleBinOp2::printExpr(void) {
  logPrintf("(");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(" %c ", op == SV_ADD ? '+' : '-');
  if (s2->name) s2->printName();
  else s2->printExpr();
  logPrintf(")");
}

void svTripleMatrixMult::printExpr(void) {
  logPrintf("(m * ");
  if (s->name) s->printName();
  else s->printExpr();
  logPrintf(")");
}

#if 0

//////////////////////////////////////////////////////////////////////
//
// svContext::svContext()
//
//////////////////////////////////////////////////////////////////////
svContext::svContext(int numLinks, int totalJoints, int NumEndPoints) {
  dim = numLinks;
  max = nj = totalJoints+1;
  numEndPoints = NumEndPoints;

  // allocate pointer arrays for svAtoms
  F = new svTripleResult *[dim];
  N = new svTripleResult *[dim];
  f = new svTripleResult *[dim];
  n = new svTripleResult *[dim];

  vDot = new svTripleResult *[dim];
  vcDot = new svTripleResult *[dim];
  omegaDot = new svTripleResult *[dim];
  
  torque = new svScalarResult *[dim-1];
  thetaDotDot = new svScalar *[dim-1];
  
  toolForceSum = new svTripleResult *[dim];
  toolTorqueSum = new svTripleResult *[dim];
  toolForce = new svTripleResult *[numEndPoints];
  toolTorque = new svTripleResult *[numEndPoints];
  payloadForce = new svTripleResult *[numEndPoints];
  payloadTorque = new svTripleResult *[numEndPoints];
  appliedForce = new svTriple *[numEndPoints];
  appliedTorque = new svTriple *[numEndPoints];

  payloadMA = new svMultOp1 *[numEndPoints];
  payloadIW = new svTripleMatrixMult *[numEndPoints];

  // baseAcceleration and baseOmegaDot are only used by root chains,
  // and are allocated in serialChain::buildTorqueEqns()
  baseAcceleration = NULL;
  baseOmegaDot = NULL;

  // fill in the arrays
  int i;

  for (i = 0; i < dim; i++) {
    F[i] = new svTripleResult(nj);
    N[i] = new svTripleResult(nj);
    f[i] = new svTripleResult(nj);
    n[i] = new svTripleResult(nj);

    vDot[i] = new svTripleResult(nj);
    vcDot[i] = new svTripleResult(nj);
    omegaDot[i] = new svTripleResult(nj);
    if (i < dim-1) {
      torque[i] = new svScalarResult(nj);
      thetaDotDot[i] = new svScalar(nj);
      thetaDotDot[i]->clear();
    }

  }

  // these are allocated as necessary in buildTorqueEqns 
  bzero(toolForceSum, dim*sizeof(void *));
  bzero(toolTorqueSum, dim*sizeof(void *));
  bzero(toolForce, numEndPoints*sizeof(void *));
  bzero(toolTorque, numEndPoints*sizeof(void *));
  bzero(payloadForce, numEndPoints*sizeof(void *));
  bzero(payloadTorque, numEndPoints*sizeof(void *));
  bzero(appliedForce, numEndPoints*sizeof(void *));
  bzero(appliedTorque, numEndPoints*sizeof(void *));

  for (i = 0; i < dim; i++) {
    vDot[i]->ref();
    vcDot[i]->ref();
    omegaDot[i]->ref();
    F[i]->ref();
    N[i]->ref();
    f[i]->ref();
    n[i]->ref();
    if (i < dim-1) {
      torque[i]->ref();
      thetaDotDot[i]->ref();
    }
  }
  
  damping = new double[dim];
  thetaDot = new double[dim];
  actI = new double[dim];
  omega = new triple[dim];
  vDotTerms = new triple[dim];
  vcDotTerms = new triple[dim];
  omegaDotTerms = new triple[dim];
  inertialGunk = new triple[dim];
  
  endPtPos = new triple[dim];
  endPtGunk = new triple[dim];
  endPtGunk2 = new triple[dim];

  pc = new triple[dim];
  p = new triple[dim];
  v1 = new triple[dim];

  bzero(damping, dim*sizeof(double));
  bzero(thetaDot, dim*sizeof(double));
  bzero(actI, dim*sizeof(double));
  bzero(omega, dim*sizeof(triple));
  bzero(vDotTerms, dim*sizeof(triple));
  bzero(vcDotTerms, dim*sizeof(triple));
  bzero(omegaDotTerms, dim*sizeof(triple));
  bzero(inertialGunk, dim*sizeof(triple));
  bzero(endPtPos, dim*sizeof(triple));
  bzero(endPtGunk, dim*sizeof(triple));
  bzero(endPtGunk2, dim*sizeof(triple));
  bzero(pc, dim*sizeof(triple));
  bzero(p, dim*sizeof(triple));
  bzero(v1, dim*sizeof(triple));

  toolFlags = new int[numEndPoints];
  bzero(toolFlags, numEndPoints*sizeof(int));

  setNames();
}

svContext::~svContext(void) {
  freeNames();

  int i;
  for (i = 0; i < dim; i++) {
    vDot[i]->unref();
    vcDot[i]->unref();
    omegaDot[i]->unref();
    F[i]->unref();
    N[i]->unref();
    f[i]->unref();
    n[i]->unref();
    if (i < dim-1) {
      torque[i]->unref();
      thetaDotDot[i]->unref();
    }
    if (toolForceSum[i]) toolForceSum[i]->unref();
    if (toolTorqueSum[i]) toolTorqueSum[i]->unref();
  }
  for (i = 0; i < numEndPoints; i++) {
    if (toolForce[i]) toolForce[i]->unref();
    if (toolTorque[i]) toolTorque[i]->unref();
    if (payloadTorque[i]) payloadTorque[i]->unref();
    if (payloadForce[i]) payloadForce[i]->unref();
    if (appliedTorque[i]) appliedTorque[i]->unref();
    if (appliedForce[i]) appliedForce[i]->unref();
  }

  if (baseAcceleration) baseAcceleration->unref();
  if (baseOmegaDot) baseOmegaDot->unref();


  // delete svAtom arrays
  delete [] F;
  delete [] N;
  delete [] f;
  delete [] n;
  delete [] vDot;
  delete [] vcDot;
  delete [] omegaDot;
  delete [] torque;
  delete [] thetaDotDot;
  delete [] toolForceSum;
  delete [] toolTorqueSum;
  delete [] toolForce;
  delete [] toolTorque;
  delete [] payloadForce;
  delete [] payloadTorque;
  delete [] appliedForce;
  delete [] appliedTorque;
  delete [] payloadMA;
  delete [] payloadIW;

  // delete normal arrays
  delete [] inertialGunk;
  delete [] thetaDot;
  delete [] omega;
  delete [] vDotTerms;
  delete [] vcDotTerms;
  delete [] omegaDotTerms;  
  delete [] pc;
  delete [] p;
  delete [] v1;
  delete [] actI;
  delete [] damping;
  delete [] endPtPos;
  delete [] endPtGunk;
  delete [] endPtGunk2;
  delete [] toolFlags; 
}

void makeName(svAtom *s, const char *arrName, int index) {
  char buf[200];
  char *str;
  
  sprintf(buf, "%s[%d]", arrName, index);
  str = new char[strlen(buf)+1];
  strcpy(str, buf);
  s->name = str;
}

void svContext::setNames(void) {
  for (int i = 0; i < dim; i++) {
    makeName(F[i], "F", i);
    makeName(N[i], "N", i);
    makeName(f[i], "f", i);
    makeName(n[i], "n", i);
    makeName(vDot[i], "vDot", i);
    makeName(vcDot[i], "vcDot", i);
    makeName(omegaDot[i], "omegaDot", i);
    if (i < dim-1) {
      makeName(torque[i], "torque", i);
      makeName(thetaDotDot[i], "thetaDotDot", i);
    }
  }
}

void svContext::freeNames(void) {
  int i;

  for (i = 0; i < dim; i++) {
    delete [] F[i]->name;
    delete [] N[i]->name;
    delete [] n[i]->name;
    delete [] f[i]->name;
    delete [] vDot[i]->name;
    delete [] vcDot[i]->name;
    delete [] omegaDot[i]->name;
    if (i < dim-1) {
      delete [] torque[i]->name;
      delete [] thetaDotDot[i]->name;
    }
    if (toolForceSum[i]) delete [] toolForceSum[i]->name;
    if (toolTorqueSum[i]) delete [] toolTorqueSum[i]->name;
  }

  for (i = 0; i < numEndPoints; i++) {
    if (toolForce[i]) delete [] toolForce[i]->name;
    if (toolTorque[i]) delete [] toolTorque[i]->name;
    if (payloadForce[i]) delete [] payloadForce[i]->name;
    if (payloadTorque[i]) delete [] payloadTorque[i]->name;
    if (appliedForce[i]) delete [] appliedForce[i]->name;
    if (appliedTorque[i]) delete [] appliedTorque[i]->name;
  }
}

void svContext::print(int printValue) {
  int i;

  logPrintf("\noutward iterations: \n");
  if (baseAcceleration) {
    baseAcceleration->print(printValue);
  }
  if (baseOmegaDot) {
    baseOmegaDot->print(printValue);
  }

  for (i = 0; i < dim; i++) {
    if (i < dim-1) {
      thetaDotDot[i]->print(printValue);
    }
    omegaDot[i]->print(printValue);
    vDot[i]->print(printValue);
    if (i > 0) {
      vcDot[i]->print(printValue);
      F[i]->print(printValue);
      N[i]->print(printValue);
    }
  }

  logPrintf("\ninward iterations: \n");
  for (i = dim-1; i >= 0; i--) {
    if (toolForceSum[i]) toolForceSum[i]->print(printValue);
    if (toolTorqueSum[i]) toolTorqueSum[i]->print(printValue);
    
    f[i]->print(printValue);
    n[i]->print(printValue);

    if (i < dim-1) {
      torque[i]->print(printValue);
    }
  }

  for (i = numEndPoints-1; i >= 0; i--) {
    if (toolForce[i]) toolForce[i]->print(printValue);
    if (toolTorque[i]) toolTorque[i]->print(printValue);
    if (toolFlags[i] & 1) {
      if (payloadForce[i]) payloadForce[i]->print(printValue);
      if (payloadTorque[i]) payloadTorque[i]->print(printValue);
    }
    if (toolFlags[i] & 2) {
      if (appliedForce[i]) appliedForce[i]->print(printValue);
      if (appliedTorque[i]) appliedTorque[i]->print(printValue);
    }
  }

  if (printValue) {
    for (i = 0; i < dim; i++) {
      logPrintf("-----joint/link %d-----\n", i);
      if (i < dim-1) logPrintf("  damping: %g\n", damping[i]);
      if (i < dim-1) logPrintf("  thetaDot: %g\n", thetaDot[i]);
      if (i < dim-1) logPrintf("  actI: %g\n", actI[i]);
      logPrintf("  "); LPRINT_TRIPLE(omega[i]);
      logPrintf("  "); LPRINT_TRIPLE(vDotTerms[i]);
      logPrintf("  "); LPRINT_TRIPLE(vcDotTerms[i]);
      logPrintf("  "); LPRINT_TRIPLE(omegaDotTerms[i]);
      logPrintf("  "); LPRINT_TRIPLE(inertialGunk[i]);
      logPrintf("  "); LPRINT_TRIPLE(pc[i]);
      logPrintf("  "); LPRINT_TRIPLE(p[i]);
      logPrintf("  "); LPRINT_TRIPLE(v1[i]);
    }
    /*
    for (int j = 0; j < endPoints->n; j++) {
      endPointRec *e = getEndPoint(j);
      i = e->linkIndex;
      logPrintf("  "); LPRINT_TRIPLE(endPtPos[i]);
      logPrintf("  "); LPRINT_TRIPLE(endPtGunk[i]);
      logPrintf("  "); LPRINT_TRIPLE(endPtGunk2[i]);
    }
    */
  }
}

void svContext::printFlags(void) {
  int i;

  logPrintf("\noutward iterations: \n");
  if (baseAcceleration) {
    baseAcceleration->printFlags();
  }
  if (baseOmegaDot) {
    baseOmegaDot->printFlags();
  }

  for (i = 0; i < dim; i++) {
    if (i < dim-1) {
      thetaDotDot[i]->printFlags();
    }
    omegaDot[i]->printFlags();
    vDot[i]->printFlags();
    if (i > 0) {
      vcDot[i]->printFlags();
      F[i]->printFlags();
      N[i]->printFlags();
    }
  }

  logPrintf("\ninward iterations: \n");
  for (i = dim-1; i >= 0; i--) {
    if (toolForceSum[i]) toolForceSum[i]->printFlags();
    if (toolTorqueSum[i]) toolTorqueSum[i]->printFlags();
    
    f[i]->printFlags();
    n[i]->printFlags();

    if (i < dim-1) {
      torque[i]->printFlags();
    }
  }
  for (i = numEndPoints-1; i >= 0; i--) {
    if (toolForce[i]) toolForce[i]->printFlags();
    if (toolTorque[i]) toolTorque[i]->printFlags();
    if (toolFlags[i] & 1) {
      if (payloadForce[i]) payloadForce[i]->printFlags();
      if (payloadTorque[i]) payloadTorque[i]->printFlags();
    }
    if (toolFlags[i] & 2) {
      if (appliedForce[i]) appliedForce[i]->printFlags();
      if (appliedTorque[i]) appliedTorque[i]->printFlags();
    }
  }
}

void svContext::printDirty(void) {
  int i;

  logPrintf("\noutward iterations: \n");
  if (baseAcceleration) {
    baseAcceleration->printDirty();
  }
  if (baseOmegaDot) {
    baseOmegaDot->printDirty();
  }

  for (i = 0; i < dim; i++) {
    if (i < dim-1) {
      thetaDotDot[i]->printDirty();
    }
    omegaDot[i]->printDirty();
    vDot[i]->printDirty();
    if (i > 0) {
      vcDot[i]->printDirty();
      F[i]->printDirty();
      N[i]->printDirty();
    }
  }

  logPrintf("\ninward iterations: \n");
  for (i = dim-1; i >= 0; i--) {
    if (toolForceSum[i]) toolForceSum[i]->printDirty();
    if (toolTorqueSum[i]) toolTorqueSum[i]->printDirty();
    
    f[i]->printDirty();
    n[i]->printDirty();

    if (i < dim-1) {
      torque[i]->printDirty();
    }
  }
  for (i = numEndPoints-1; i >= 0; i--) {
    if (toolForce[i]) toolForce[i]->printDirty();
    if (toolTorque[i]) toolTorque[i]->printDirty();
    if (toolFlags[i] & 1) {
      if (payloadForce[i]) payloadForce[i]->printDirty();
      if (payloadTorque[i]) payloadTorque[i]->printDirty();
    }
    if (toolFlags[i] & 2) {
      if (appliedForce[i]) appliedForce[i]->printDirty();
      if (appliedTorque[i]) appliedTorque[i]->printDirty();
    }
  }
}

void svContext::printCollapsed(vector &acc, int addConst) {
  int i;

  logPrintf("\noutward iterations: \n");
  if (baseAcceleration) {
    baseAcceleration->printCollapsed(acc, addConst);
  }
  if (baseOmegaDot) {
    baseOmegaDot->printCollapsed(acc, addConst);
  }

  for (i = 0; i < dim; i++) {
    if (i < dim-1) {
      thetaDotDot[i]->printCollapsed(acc, addConst);
    }
    omegaDot[i]->printCollapsed(acc, addConst);
    vDot[i]->printCollapsed(acc, addConst);
    if (i > 0) {
      vcDot[i]->printCollapsed(acc, addConst);
      F[i]->printCollapsed(acc, addConst);
      N[i]->printCollapsed(acc, addConst);
    }
  }

  logPrintf("\ninward iterations: \n");
  for (i = dim-1; i >= 0; i--) {
    if (toolForceSum[i]) toolForceSum[i]->printCollapsed(acc, addConst);
    if (toolTorqueSum[i]) toolTorqueSum[i]->printCollapsed(acc, addConst);

    f[i]->printCollapsed(acc, addConst);
    n[i]->printCollapsed(acc, addConst);

    if (i < dim-1) {
      torque[i]->printCollapsed(acc, addConst);
    }
  } 
  for (i = numEndPoints-1; i >= 0; i--) {
    if (toolForce[i]) toolForce[i]->printCollapsed(acc, addConst);
    if (toolTorque[i]) toolTorque[i]->printCollapsed(acc, addConst);
    if (toolFlags[i] & 1) {
      if (payloadForce[i]) payloadForce[i]->printCollapsed(acc, addConst);
      if (payloadTorque[i]) payloadTorque[i]->printCollapsed(acc, addConst);
    }
    if (toolFlags[i] & 2) {
      if (appliedForce[i]) appliedForce[i]->printCollapsed(acc, addConst);
      if (appliedTorque[i]) appliedTorque[i]->printCollapsed(acc, addConst);
    }
  }

  for (i = 0; i < dim; i++) {
    logPrintf("-----joint/link %d-----\n", i);
    logPrintf("  damping: %g\n", damping[i]);
    logPrintf("  thetaDot: %g\n", thetaDot[i]);
    logPrintf("  actI: %g\n", actI[i]);
    logPrintf("  "); LPRINT_TRIPLE(omega[i]);
    logPrintf("  "); LPRINT_TRIPLE(vDotTerms[i]);
    logPrintf("  "); LPRINT_TRIPLE(vcDotTerms[i]);
    logPrintf("  "); LPRINT_TRIPLE(omegaDotTerms[i]);
    logPrintf("  "); LPRINT_TRIPLE(inertialGunk[i]);
    logPrintf("  "); LPRINT_TRIPLE(pc[i]);
    logPrintf("  "); LPRINT_TRIPLE(p[i]);
    logPrintf("  "); LPRINT_TRIPLE(v1[i]);
  }
}

void svContext::eval(int onlyConst, int *locked) {
  for (int i = 0; i < dim-1; i++) {
    if (!locked || !locked[i]) {
      torque[i]->eval(onlyConst);
    }
  }
}

void svContext::setDirtyFlags(void) {
  for (int i = 0; i < dim-1; i++) {
    torque[i]->setDirtyFlag();
  }
}

void svContext::resize(int newSize) {
  nj = newSize+1;
  for (int i = 0; i < dim-1; i++) {
    torque[i]->resize(nj);
  }
}

int svContext::updateFlags(void) {
  int retval = 1;
  for (int i = 0; i < dim-1; i++) { 
    if (torque[i]->dirty) {
      retval &= torque[i]->updateFlags();
    }
  }

  return retval;
}


//////////////////////////////////////////////////////////////////////
//
//  svBaseContext::svBaseContext
//
//////////////////////////////////////////////////////////////////////
svBaseContext::svBaseContext(int numDOF, int totalDOF, int NumBaseChains) {
  nj = totalDOF+1;
  numBaseChains = NumBaseChains;

  // allocate pointer arrays for svAtoms
  F = new svTripleResult(nj);
  N = new svTripleResult(nj);
  f = new svTripleResult(nj);
  n = new svTripleResult(nj);
   
  vDot = new svTripleResult(nj);
  omegaDot = new svTripleResult(nj);
  xDotDot = new svTriple(nj);
  thetaDotDot = new svTriple(nj);
  
  chainAcceleration = new svTripleResult *[numBaseChains];
  chainForce = new svTripleResult *[numBaseChains];
  chainTorque = new svTripleResult *[numBaseChains];

  if (numBaseChains > 0) {
    chainForceSum = new svTripleResult(nj);   
    chainTorqueSum = new svTripleResult(nj);  
    chainForceSum->ref();
    chainTorqueSum->ref();
  } else {
    chainForceSum = NULL;
    chainTorqueSum = NULL;
  }

  baseAcceleration = new svTriple(nj);  
  baseOmegaDot = new svTriple(nj); 
  baseAcceleration->ref();
  baseOmegaDot->ref();

  // fill in the arrays
  int i;

  for (i = 0; i < numBaseChains; i++) {
    chainAcceleration[i] = new svTripleResult(nj);
    chainTorque[i] = new svTripleResult(nj);
    chainForce[i] = new svTripleResult(nj);
  }

  F->ref();
  N->ref();
  f->ref();
  n->ref();
  vDot->ref();
  omegaDot->ref();
  xDotDot->ref();
  thetaDotDot->ref();

  F->name = "F";
  N->name = "N";
  f->name = "f";
  n->name = "n";
  vDot->name = "vDot";
  omegaDot->name = "omegaDot";
  xDotDot->name = "xDotDot";
  thetaDotDot->name = "thetaDotDot";
  baseAcceleration->name = "baseAcceleration";
  baseOmegaDot->name = "baseOmegaDot";

  for (i = 0; i < numBaseChains; i++) {
    chainAcceleration[i]->ref();
    chainForce[i]->ref();
    chainTorque[i]->ref();
  }
  if (numBaseChains > 0) {
    chainForceSum->name = "chainForceSum";
    chainTorqueSum->name = "chainTorqueSum";
  }

  I = new matrix(3, 3);
  chainPos = new triple[numBaseChains];
  chainAccelTerms = new triple[numBaseChains];

  for (i = 0; i < numBaseChains; i++) {
    bzero(chainPos, numBaseChains*sizeof(triple));
    bzero(chainAccelTerms, numBaseChains*sizeof(triple));
  }
  
  setNames();
}

svBaseContext::~svBaseContext(void) {  
  freeNames();

  vDot->unref();
  omegaDot->unref();
  xDotDot->unref();
  thetaDotDot->unref();
  F->unref();
  N->unref();
  f->unref();
  n->unref();

  delete I;

  for (int i = 0; i < numBaseChains; i++) {
    if (chainAcceleration[i]) chainAcceleration[i]->unref();
    if (chainForce[i]) chainForce[i]->unref();
    if (chainTorque[i]) chainTorque[i]->unref();
  }

  if (chainForceSum) chainForceSum->unref();
  if (chainTorqueSum) chainTorqueSum->unref();

  if (baseAcceleration) baseAcceleration->unref();
  if (baseOmegaDot) baseOmegaDot->unref();

  // delete svAtom arrays
  delete [] chainAcceleration;
  delete [] chainTorque;
  delete [] chainForce;

  // delete normal arrays
  delete [] chainPos;
  delete [] chainAccelTerms;
}

void svBaseContext::setNames(void) {
  for (int i = 0; i < numBaseChains; i++) {
    makeName(chainAcceleration[i], "chainAcceleration", i);
    makeName(chainForce[i], "chainForce", i);
    makeName(chainTorque[i], "chainTorque", i);
  }
}

void svBaseContext::freeNames(void) {
  for (int i = 0; i < numBaseChains; i++) {
    delete [] chainAcceleration[i]->name;
    delete [] chainForce[i]->name;
    delete [] chainTorque[i]->name;
  }
}

void svBaseContext::print(int printValue) {
  int i;

  n->print(printValue);
  f->print(printValue);
  N->print(printValue);
  F->print(printValue);
  vDot->print(printValue);
  omegaDot->print(printValue);
  xDotDot->print(printValue);
  thetaDotDot->print(printValue);
  if (chainForceSum) chainForceSum->print(printValue);
  if (chainTorqueSum) chainTorqueSum->print(printValue);

  for (i = 0; i < numBaseChains; i++) {
    if (chainAcceleration[i]) chainAcceleration[i]->print(printValue);
    if (chainForce[i]) chainForce[i]->print(printValue);
    if (chainTorque[i]) chainTorque[i]->print(printValue);
  }

  if (baseAcceleration) {
    baseAcceleration->print(printValue);
  }
  if (baseOmegaDot) {
    baseOmegaDot->print(printValue);
  }

  if (printValue) {
    logPrintf("m: %.9f\n", m);
    LPRINT_MATRIX(*I);
    LPRINT_TRIPLE(inertialGunk);
    LPRINT_TRIPLE(xDot);
    LPRINT_TRIPLE(omega);
    LPRINT_TRIPLE(com);
    for (i = 0; i < numBaseChains; i++) {
      LPRINT_TRIPLE(chainPos[i]);
      //LPRINT_TRIPLE(chainAccelTerms[i]);
    }
  }
}

void svBaseContext::printFlags(void) {
  int i;

  n->printFlags();
  f->printFlags();
  N->printFlags();
  F->printFlags();
  vDot->printFlags();
  omegaDot->printFlags();
  xDotDot->printFlags();
  thetaDotDot->printFlags();
  if (chainForceSum) chainForceSum->printFlags();
  if (chainTorqueSum) chainTorqueSum->printFlags();

  for (i = 0; i < numBaseChains; i++) {
    if (chainAcceleration[i]) chainAcceleration[i]->printFlags();
    if (chainForce[i]) chainForce[i]->printFlags();
    if (chainTorque[i]) chainTorque[i]->printFlags();
  }

  if (baseAcceleration) {
    baseAcceleration->printFlags();
  }
  if (baseOmegaDot) {
    baseOmegaDot->printFlags();
  }
}

void svBaseContext::printDirty(void) {
  int i;

  n->printDirty();
  f->printDirty();
  N->printDirty();
  F->printDirty();
  vDot->printDirty();
  omegaDot->printDirty();
  xDotDot->printDirty();
  thetaDotDot->printDirty();
  if (chainForceSum) chainForceSum->printDirty();
  if (chainTorqueSum) chainTorqueSum->printDirty();

  for (i = 0; i < numBaseChains; i++) {
    if (chainAcceleration[i]) chainAcceleration[i]->printDirty();
    if (chainForce[i]) chainForce[i]->printDirty();
    if (chainTorque[i]) chainTorque[i]->printDirty();
  }

  if (baseAcceleration) {
    baseAcceleration->printDirty();
  }
  if (baseOmegaDot) {
    baseOmegaDot->printDirty();
  }
}

void svBaseContext::printCollapsed(vector &acc, int addConst) {
  int i;

  n->printCollapsed(acc, addConst);
  f->printCollapsed(acc, addConst);
  N->printCollapsed(acc, addConst);
  F->printCollapsed(acc, addConst);
  vDot->printCollapsed(acc, addConst);
  omegaDot->printCollapsed(acc, addConst);
  xDotDot->printCollapsed(acc, addConst);
  thetaDotDot->printCollapsed(acc, addConst);
  if (chainForceSum) chainForceSum->printCollapsed(acc, addConst);
  if (chainTorqueSum) chainTorqueSum->printCollapsed(acc, addConst);
  for (i = 0; i < numBaseChains; i++) {
    if (chainAcceleration[i]) chainAcceleration[i]->printCollapsed(acc, addConst);
    if (chainForce[i]) chainForce[i]->printCollapsed(acc, addConst);
    if (chainTorque[i]) chainTorque[i]->printCollapsed(acc, addConst);
  }

  if (baseAcceleration) {
    baseAcceleration->printCollapsed(acc, addConst);
  }
  if (baseOmegaDot) {
    baseOmegaDot->printCollapsed(acc, addConst);
  }
  logPrintf("m: %.9f\n", m);
  LPRINT_MATRIX(*I);
  LPRINT_TRIPLE(inertialGunk);
  LPRINT_TRIPLE(xDot);
  LPRINT_TRIPLE(omega);
  LPRINT_TRIPLE(com);
  for (i = 0; i < numBaseChains; i++) {
    LPRINT_TRIPLE(chainPos[i]);
    LPRINT_TRIPLE(chainAccelTerms[i]);
  }
}

void svBaseContext::eval(int onlyConst) {
  f->eval(onlyConst);
  n->eval(onlyConst);
  N->eval(onlyConst);
}

void svBaseContext::setDirtyFlags(void) {
  f->setDirtyFlag();
  n->setDirtyFlag();
  N->setDirtyFlag();
}

void svBaseContext::resize(int newSize) {
  nj = newSize+1;
  f->resize(nj);
  n->resize(nj);
  N->resize(nj);
}

int svBaseContext::updateFlags(void) { 
  int retval = 1;
  if (f->dirty) retval &= f->updateFlags();
  if (n->dirty) retval &= n->updateFlags();
  if (N->dirty) retval &= N->updateFlags();
  if (F->dirty) retval &= F->updateFlags();

  return retval;
}

#endif
