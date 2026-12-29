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
//   $Id: svals.cxx,v 1.19 2003/02/12 01:04:46 xrayjones Exp $
//
// Change history:
//   $Log: svals.cxx,v $
//   Revision 1.19  2003/02/12 01:04:46  xrayjones
//   Added dependent include files
//
//   Revision 1.18  2002/01/28 06:26:11  xrayjones
//   Removed printfs
//
//   Revision 1.17  2001/12/13 21:45:26  xrayjones
//   Fixing bugs found by Insure
//
//   Revision 1.16  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>

#include <dynoSvals.h>

#define DYNO_SVAL_CHECKS 0

void setflags(char *flags, int n) {
  for (int i = 0; i < n; i++) flags[i] = 1;
}

int svAtom::computeVars(void) {
  int last;
  vcnt = 0;

  for (int i = 0; i < n; i++) {
    if (flags[i]) {
      if (vcnt == 0) {
        vars[vcnt++] = i;
        last = i;
      } else {
        vars[vcnt++] = i - last;
        last = i;
      }
    }
  }
  vars[vcnt] = -1;

  return 1;
}

int svAtom::checkFlags(void) {
  int i;
  int error = 0;

  if (flags && !vars || !flags && vars) {
    logError("svAtom::checkFlags");
    printName();
    logPrintf("flags/vars allocation mismatch (%p vs %p)\n", flags, vars);
  }
  for (i = 0; i < n; i++) {
    if (flags && flags[i]) break;
  }
#if 0
  if (i == n) {
    logError("svAtom::checkFlags");
    printName();
    logPrintf(" - no flags set!\n");
  }
#endif
  int j = 0;
  for (i = 0; vars[i] >= 0 && i < n; i++) {
    j += vars[i];
    if (j >= n || j < 0) {
      logError("svAtom::checkFlags");
      printName();
      logPrintf("  bad var[%d] -> %d (>= %d)\n", j, vars[i], n);
      error = 1;
      continue;
    }
    if (!flags[j]) {
      logError("svAtom::checkFlags");
      printName();
      logPrintf("  var[%d] = %d, but flags[%d] = %d (n = %d)\n", i, vars[i],
                vars[i], flags[j], n);
      error = 1;
    }
  }
  if (i != vcnt) {
    logError("checkFlags");
    printName();
    logPrintf("  Bad vcnt = %d (found vars[%d] = %d)\n", vcnt, i, vars[i]);
    error = 1;
  }
  if (i == n && vars[n] != -1) {
    logError("checkFlags");
    printName();
    logPrintf("  didn't find a terminating var.\n");
    error = 1;
  }

  if (error) {
    return 0;
  }
  return 1;
}

svScalar::svScalar(int N) {
  max = n = N;
  if (n > 0) {
    v = new double[N];
    flags = new char[N];
    vars = new int[N + 1];
    bzero(v, n * sizeof(double));
    bzero(flags, n * sizeof(char));
    bzero(vars, (n + 1) * sizeof(int));
    myMem = 1;
  } else {
    v = NULL;
    flags = NULL;
    vars = NULL;
    myMem = 0;
  }
}

svScalar::~svScalar(void) {
  if (myMem) {
    if (v) {
      delete[] v;
    }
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
  } else
    logPrintf("(nil)");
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
  for (i = 1; i < n; i++) {
    if (flags[i]) sum += acc(i - 1) * v[i];
  }

  return sum;
}

int svScalar::resize(int newSize) {
  int retval = 0;

  if (newSize > max) {
    if (myMem) {
      double *newV = new double[newSize];
      bzero(newV, newSize * sizeof(double));
      if (v) {
        bcopy(v, newV, n * sizeof(double));
        delete[] v;
      }
      v = newV;
      // logPrintf("svScalar::resize: allocating v = %p\n", newV);

      char *newFlags = new char[newSize];
      int *newVars = new int[newSize + 1];

      bzero(newFlags, newSize * sizeof(char));
      bzero(newVars, (newSize + 1) * sizeof(int));

      if (flags) {
        bcopy(flags, newFlags, n * sizeof(char));
        delete[] flags;
      }
      if (vars) {
        delete[] vars;
      }
      flags = newFlags;
      vars = newVars;
      computeVars();

      retval = 1;  // since we changed our array pointers
    }
    max = newSize;
  }

  n = newSize;

#if DYNO_SVAL_CHECKS
  if (!checkFlags()) {
    return retval;
  }
#endif

  return retval;
}

void svScalar::set(double d) {
  bzero(v + 1, (n - 1) * sizeof(double));
  bzero(flags, n * sizeof(char));
  v[0] = d;
  flags[0] = 1;
  vars[0] = 0;
  vars[1] = -1;
  vcnt = 1;
}

void svScalar::clear(void) {
  bzero(v, n * sizeof(double));
  bzero(flags, n * sizeof(char));
  vars[0] = -1;
  vcnt = 0;
}

svTriple::svTriple(int N) {
  max = n = N;
  if (n > 0) {
    v[0] = new double[3 * n];
    v[1] = v[0] + n;
    v[2] = v[1] + n;
    flags = new char[n];
    vars = new int[n + 1];
    clear();
    // setflags(flags, n);
    myMem = 1;
  } else {
    v[0] = v[1] = v[2] = NULL;
    flags = NULL;
    vars = NULL;
    n = 0;
    myMem = 0;
  }
}

svTriple::~svTriple(void) {
  if (myMem && n > 0) {
    delete[] v[0];  // other v's are pointers into same mem
  }
  n = -1;
}

int svTriple::resize(int newSize) {
  int retval = 0;

  if (newSize > max) {
    if (myMem) {
#if DYNO_SVAL_DEBUG
      logPrintf("\nsvTriple::resize\n");
      printFlags();
#endif
      // need to reallocate arrays
      double *newV = new double[newSize * 3];
      bzero(newV, 3 * newSize * sizeof(double));
      if (v[0]) {
        bcopy(v[0], newV, n * sizeof(double));
        bcopy(v[1], newV + newSize, n * sizeof(double));
        bcopy(v[2], newV + newSize * 2, n * sizeof(double));
        delete[] v[0];
      }
      v[0] = newV;
      v[1] = v[0] + newSize;
      v[2] = v[1] + newSize;

      char *newFlags = new char[newSize];
      int *newVars = new int[newSize + 1];

      bzero(newFlags, newSize * sizeof(char));
      bzero(newVars, (newSize + 1) * sizeof(int));

      if (flags) {
        bcopy(flags, newFlags, n * sizeof(char));
        delete[] flags;
        delete[] vars;
      }
      flags = newFlags;
      vars = newVars;
#if DYNO_SVAL_DEBUG
      printFlags();
#endif
      computeVars();
#if DYNO_SVAL_DEBUG
      printFlags();
#endif
      retval = 1;  // since we changed array pointers
    }
    max = newSize;
  }

  n = newSize;

#if DYNO_SVAL_CHECKS
  if (!checkFlags()) {
    printFlags();
    return retval;
  }
#endif

  return retval;
}

void svTriple::set(const triple &t) {
  bzero(v[0], max * 3 * sizeof(double));
  v[0][0] = t(0);
  v[1][0] = t(1);
  v[2][0] = t(2);
  bzero(flags, n * sizeof(char));
  flags[0] = 1;
  vars[0] = 0;
  vars[1] = -1;
  vcnt = 1;
}

void svTriple::clear(void) {
  bzero(v[0], max * 3 * sizeof(double));
  bzero(flags, max * sizeof(char));
  vars[0] = -1;
  vcnt = 0;
}

void svTriple::printVal(void) {
  logPrintf("<");
  for (int j = 0; j < 3; j++) {
    logPrintf(" [ ");
    if (v[j]) {
      for (int i = 0; i < n; i++) {
        logPrintf("%g ", v[j][i]);
      }
    } else
      logPrintf("(nil)");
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
      sum(0) += acc(i - 1) * v[0][i];
      sum(1) += acc(i - 1) * v[1][i];
      sum(2) += acc(i - 1) * v[2][i];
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
      vars = stemp->vars;
      vcnt = stemp->vcnt;
      retval = 1;  // since our pointers changed
    }
    max = s->max;
    n = s->n;
  }

#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return retval;
#endif

  return retval;
}

void svScalarResult::printExpr(void) {
  if (s) {
    if (s->name)
      s->printName();
    else
      s->printExpr();
  } else
    logPrintf(" (nil)\n");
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
    if (flags) {
      delete[] flags;
    }
    if (v[0]) {
      delete[] v[0];  // other v's are pointers into same mem
    }
    if (vars) {
      delete[] vars;
    }
    v[0] = v[1] = v[2] = NULL;
    flags = NULL;
    vars = NULL;
    myMem = 0;
  }

  if (other) {
    // using other's memory
    myMem = 0;
    s = other;
    s->ref();
    // change pointers for v and flags to point to other
    v[0] = other->v[0];
    v[1] = other->v[1];
    v[2] = other->v[2];
    flags = other->flags;
    vars = other->vars;
    vcnt = other->vcnt;
    setDirtyFlag2(this, s, 1);
    sign = 1;
  } else /* other == NULL && myMem == 0 */ {
    // in this case, v[] and flags[] pointed to another s-val's data,
    // so we want to create flags[] for this and remove pointers to v[]

    flags = new char[n];
    vars = new int[n + 1];

    bzero(flags, n * sizeof(char));
    bzero(vars, (n + 1) * sizeof(int));

    vars[0] = -1;
    vcnt = 0;

    v[0] = new double[3 * n * sizeof(double)];
    v[1] = v[0] + n;
    v[2] = v[1] + n;
    myMem = 1;
    max = n;
    bzero(v[0], 3 * n * sizeof(double));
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
      v[0] = st->v[0];
      v[1] = st->v[1];
      v[2] = st->v[2];
      flags = s->flags;
      vars = s->vars;
      vcnt = s->vcnt;
    } else {
      copyFlags(s);
      computeVars();
    }
  } else if (p) {
    // clear flags
    bzero(flags, n * sizeof(char));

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
    computeVars();
  } else {
    if (svalVerboseLevel >= SO_DEBUG) logPrintf("  -- no children\n");
    if (!flags) flags = new char[n];
    bzero(flags, n * sizeof(char));
    computeVars();
    myMem = 1;
  }
  return retval;
}

void svTripleResult::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif

  if (p) {
    // need to sum up v[] from each svTriple in p->list[]
    int i;

    if (onlyConst) {
      v[0][0] = v[1][0] = v[2][0] = 0;
      for (i = 0; i < p->n; i++) {
        svTriple *child = (svTriple *)(p->list[i]);
        if (!child->flags) continue;
        if (child->dirty) child->eval(onlyConst);

        if (child->vars[0] == 0) {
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
      if (n < (max >> 1)) {
        // do separate bzeros
        bzero(v[0], n * sizeof(double));
        bzero(v[1], n * sizeof(double));
        bzero(v[2], n * sizeof(double));
      } else {
        // just do one big one
        bzero(v[0], 3 * max * sizeof(double));
      }

      for (i = 0; i < p->n; i++) {
        svTriple *child = (svTriple *)(p->list[i]);
        if (!child->flags) continue;
        if (child->dirty) child->eval(onlyConst);

        int j = 0;
        for (int k = 0; k < child->vcnt; k++) {
          j += child->vars[k];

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
  } else if (s) {
    // s's storage is being used
    if (s->dirty) s->eval(onlyConst);
  } else {
    // nothing has been assigned to *this, so we need to zero v[]
    if (!myMem) {
      // haven't allocated memory yet
      if (!v[0]) v[0] = new double[3 * n];
      if (!v[1]) v[1] = v[0] + n;
      if (!v[2]) v[2] = v[1] + n;

      if (!flags) flags = new char[n];
      if (!vars) vars = new int[n + 1];

      myMem = 1;
      max = n;

      if (onlyConst) {
        v[0][0] = v[1][0] = v[2][0] = 0;
        flags[0] = 0;
      } else {
        // zero the memory
        bzero(v[0], 3 * n * sizeof(double));
        bzero(flags, n * sizeof(char));
      }
      vars[0] = -1;
      vcnt = 0;
    }
  }
  dirty = 0;
}

svTripleResult &svTripleResult::operator+=(svTriple &other) {
  if (!s && !p) {
    s = &other;
    s->ref();
    v[0] = other.v[0];
    v[1] = other.v[1];
    v[2] = other.v[2];
    flags = other.flags;
    vars = other.vars;
    vcnt = other.vcnt;
    sign = 1;
    myMem = 0;
  } else {
    if (!p) {
      // need to allocate list for multiple children

      p = new ptrList(3);
      signs = new ptrList(3);

      if (!myMem) {
        // v[] just pointed to s.v, so we need to allocate a local copy
        v[0] = new double[n * 3];
        v[1] = v[0] + n;
        v[2] = v[1] + n;

        flags = new char[n];
        vars = new int[n + 1];

        bzero(flags, n * sizeof(char));
        bzero(vars, (n + 1) * sizeof(int));

        max = n;
        myMem = 1;
        copyFlags(s);
        computeVars();
        p->addPtr(s);
        signs->addPtr((void *)(intptr_t)sign);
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
      v[0] = new double[n * 3];
      v[1] = v[0] + n;
      v[2] = v[1] + n;
      bzero(v[0], 3 * n * sizeof(double));
      max = n;

      flags = new char[n];
      vars = new int[n + 1];

      bzero(flags, n * sizeof(char));
      bzero(vars, (n + 1) * sizeof(int));

      myMem = 1;
      if (s) {
        copyFlags(s);
        p->addPtr(s);
        signs->addPtr((void *)(intptr_t)sign);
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
  computeVars();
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
      vars = NULL;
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
      vars = NULL;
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
      if (stemp->resize(newSize)) retval = 1;
    }
    if (!myMem) {
      // fix pointers since s has reallocated arrays
      flags = stemp->flags;
      vars = stemp->vars;
      vcnt = stemp->vcnt;
      v[0] = stemp->v[0];
      v[1] = stemp->v[1];
      v[2] = stemp->v[2];
      retval = 1;  // since our pointers changed
    }
  }

  if (myMem) {
    retval |= svTriple::resize(newSize);
    computeVars();
  } else {
    n = max = newSize;
  }

#if DYNO_SVAL_CHECKS
  if (myMem && !checkFlags()) return retval;
#endif

  return retval;
}

void svTripleResult::printExpr(void) {
  if (p) {
    for (int i = 0; i < p->n; i++) {
      if (i > 0)
        logPrintf("  %c ", signs->list[i] ? '+' : '-');
      else if (!signs->list[0])
        logPrintf("  -");
      svAtom *stemp = (svAtom *)(p->list[i]);
      if (stemp->name)
        stemp->printName();
      else
        stemp->printExpr();
      logPrintf("\n");
    }
  } else if (s) {
    if (s->name)
      s->printName();
    else
      s->printExpr();
    logPrintf("\n");
  } else
    logPrintf(" (nil)\n");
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
        logPrintf("  child %d (%s)->refCnt is already <= 0! %d\n", i,
                  stemp->name, stemp->refCnt);
      }
#if DYNO_SVAL_DEBUG
      logPrintf("svTripleResult: ");
      if (name)
        logPrintf("%d %s ", i, name);
      else
        logPrintf("%d %p ", i, this);
      logPrintf("unref'ing %s\n", stemp->name ? stemp->name : "<no name>");
      fflush(logFP);
#endif
      stemp->unref();
    }
    delete p;
    if (signs) {
      delete signs;
    }
  }
  // if s != nil, it will get unref'd by ~svTripleOp
  // ~svTripleOp will also take care of v[]
}

void svScalarAddition::eval(int onlyConst) {
  double *v2 = ((svScalar *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  if (sign) {
    if (flags[0]) v[0] = v2[0] + *d;
    if (!onlyConst) bcopy(v2 + 1, v + 1, (n - 1) * sizeof(double));
  } else {
    int i = 0, j = 0;

    if (flags[0]) {
      v[0] = -v2[0] + *d;
      j = 1;
      i = vars[0];
    }
    if (!onlyConst) {
      for (; j < vcnt; j++) {
        i += vars[j];
        v[i] = -v2[i];
      }
    }
  }
  dirty = 0;
}

void svScalarAddition::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" + %g)", *d);
}

void svScalarAddition2::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  double *vs1 = ((svScalar *)s)->v;
  double *vs2 = s2->v;
  int i, j;
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);
  if (s2->dirty) s2->eval(onlyConst);

  if (onlyConst) {
    if (flags[0]) v[0] = vs1[0] + vs2[0];
  } else {
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[i] = vs1[i] + vs2[i];
    }
  }
  dirty = 0;
}

void svScalarAddition2::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" + ");
  if (s2->name)
    s2->printName();
  else
    s2->printExpr();
  logPrintf(")");
}

void svScalarMultiplication::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  double *v2 = ((svScalar *)s)->v;
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);

  if (onlyConst) {
    if (flags[0]) v[0] = v2[0] * (*d);
  } else {
    int i, j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[i] = v2[i] * (*d);
    }
  }
  dirty = 0;
}

void svScalarMultiplication::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" * %g)", *d);
}

void svDotProduct::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  if (s->dirty) s->eval(onlyConst);

  if (onlyConst) {
    if (flags[0]) {
      v[0] = ((svTriple *)s)->v[0][0] * (*t)(0) +
             ((svTriple *)s)->v[1][0] * (*t)(1) +
             ((svTriple *)s)->v[2][0] * (*t)(2);
    } else
      v[0] = 0;
  } else {
    int i, j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[i] = ((svTriple *)s)->v[0][i] * (*t)(0) +
             ((svTriple *)s)->v[1][i] * (*t)(1) +
             ((svTriple *)s)->v[2][i] * (*t)(2);
    }
  }

  dirty = 0;
}

void svMultOp1::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  if (s->dirty) s->eval(onlyConst);
  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = ((svTriple *)s)->v[0][0] * (*d);
      v[1][0] = ((svTriple *)s)->v[1][0] * (*d);
      v[2][0] = ((svTriple *)s)->v[2][0] * (*d);
    }
  } else {
    int i, j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = ((svTriple *)s)->v[0][i] * (*d);
      v[1][i] = ((svTriple *)s)->v[1][i] * (*d);
      v[2][i] = ((svTriple *)s)->v[2][i] * (*d);
    }
  }

  dirty = 0;
}

void svMultOp2::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  if (s->dirty) s->eval(onlyConst);

  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = ((svScalar *)s)->v[0] * (*t)(0);
      v[1][0] = ((svScalar *)s)->v[0] * (*t)(1);
      v[2][0] = ((svScalar *)s)->v[0] * (*t)(2);
    }
  } else {
    int i, j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = ((svScalar *)s)->v[i] * (*t)(0);
      v[1][i] = ((svScalar *)s)->v[i] * (*t)(1);
      v[2][i] = ((svScalar *)s)->v[i] * (*t)(2);
    }
  }

  dirty = 0;
}

void svDivOp::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  // FIX - don't use inverse
  double inv = 1.0 / (*d);
  int N = onlyConst ? 1 : n;

  if (s->dirty) s->eval(onlyConst);

  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = ((svTriple *)s)->v[0][0] * inv;
      v[1][0] = ((svTriple *)s)->v[1][0] * inv;
      v[2][0] = ((svTriple *)s)->v[2][0] * inv;
    }
  } else {
    int i, j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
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

  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = v2[1][0] * (*t)(2) - (*t)(1) * v2[2][0];
      v[1][0] = v2[2][0] * (*t)(0) - (*t)(2) * v2[0][0];
      v[2][0] = v2[0][0] * (*t)(1) - (*t)(0) * v2[1][0];
    }
  } else {
    int j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = v2[1][i] * (*t)(2) - (*t)(1) * v2[2][i];
      v[1][i] = v2[2][i] * (*t)(0) - (*t)(2) * v2[0][i];
      v[2][i] = v2[0][i] * (*t)(1) - (*t)(0) * v2[1][i];
    }
  }
  dirty = 0;
}

void svTripleRevCP::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  if (s->dirty) s->eval(onlyConst);
  int N = onlyConst ? 1 : n;

  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = v2[2][0] * (*t)(1) - (*t)(2) * v2[1][0];
      v[1][0] = v2[0][0] * (*t)(2) - (*t)(0) * v2[2][0];
      v[2][0] = v2[1][0] * (*t)(0) - (*t)(1) * v2[0][0];
    }
  } else {
    int j;
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = v2[2][i] * (*t)(1) - (*t)(2) * v2[1][i];
      v[1][i] = v2[0][i] * (*t)(2) - (*t)(0) * v2[2][i];
      v[2][i] = v2[1][i] * (*t)(0) - (*t)(1) * v2[0][i];
    }
  }
  dirty = 0;
}

void svTripleAdd::eval(int onlyConst) {
  int i;
  double **v2 = ((svTriple *)s)->v;

  // FIX
  if (!checkFlags()) return;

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
    int j = 0;
    i = 0;
    if (flags[0]) {
      j = 1;
      i = vars[0];
    }

    for (; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = v2[0][i];
      v[1][i] = v2[1][i];
      v[2][i] = v2[2][i];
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
    int j = 0;

    i = 0;
    if (flags[0]) {
      j = 1;
      i = vars[0];
    }

    for (; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = v2[0][i];
      v[1][i] = v2[1][i];
      v[2][i] = v2[2][i];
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
    int j = 0;
    i = 0;
    if (flags[0]) {
      j = 1;
      i = vars[0];
    }

    for (; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = -v2[0][i];
      v[1][i] = -v2[1][i];
      v[2][i] = -v2[2][i];
    }
  }

  dirty = 0;
}

void svTripleBinOp2::computeFlagsAndVars(void) {
  bzero(flags, n * sizeof(char));
  for (int i = 0; i < n; i++) {
    if (s->flags && s->flags[i]) flags[i] = 1;
    if (s2->flags && s2->flags[i]) flags[i] = 1;
  }
  computeVars();
}

void svTripleBinOp2::eval(int onlyConst) {
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif
  double **vs1 = ((svTriple *)s)->v;
  double **vs2 = s2->v;
  int i;

  if (s->dirty) s->eval(onlyConst);
  if (s2->dirty) s2->eval(onlyConst);

  if (onlyConst) {
    //////////////////////////////
    // just do constant terms
    //////////////////////////////
    if (s->flags && s2->flags) {
      v[0][0] = 0;
      v[1][0] = 0;
      v[2][0] = 0;
      if (s->flags[0]) {
        v[0][0] += vs1[0][0];
        v[1][0] += vs1[1][0];
        v[2][0] += vs1[2][0];
      }
      if (s2->flags[0]) {
        if (op == SV_ADD) {
          v[0][0] += vs2[0][0];
          v[1][0] += vs2[1][0];
          v[2][0] += vs2[2][0];
        } else {
          v[0][0] -= vs2[0][0];
          v[1][0] -= vs2[1][0];
          v[2][0] -= vs2[2][0];
        }
      }
    } else if (s->flags) {
      if (s->flags[0]) {
        v[0][0] = vs1[0][0];
        v[1][0] = vs1[1][0];
        v[2][0] = vs1[2][0];
      }
    } else if (s2->flags) {
      if (s2->flags[0]) {
        if (op == SV_ADD) {
          v[0][0] = vs2[0][0];
          v[1][0] = vs2[1][0];
          v[2][0] = vs2[2][0];
        } else {
          v[0][0] = -vs2[0][0];
          v[1][0] = -vs2[1][0];
          v[2][0] = -vs2[2][0];
        }
      }
    }
  } else {
    //////////////////////////////
    // do all terms
    //////////////////////////////

    int j;

    if (s->flags && s2->flags) {
#if 1
      i = 0;
      if (op == SV_ADD) {
        for (j = 0; j < vcnt; j++) {
          i += vars[j];
          v[0][i] = vs1[0][i] + vs2[0][i];
          v[1][i] = vs1[1][i] + vs2[1][i];
          v[2][i] = vs1[2][i] + vs2[2][i];
        }
      } else {
        for (j = 0; j < vcnt; j++) {
          i += vars[j];
          v[0][i] = vs1[0][i] - vs2[0][i];
          v[1][i] = vs1[1][i] - vs2[1][i];
          v[2][i] = vs1[2][i] - vs2[2][i];
        }
      }
#else
      for (j = 0; j < vcnt; j++) {
        i += vars[j];
        v[0][i] = 0;
        v[1][i] = 0;
        v[2][i] = 0;
      }

      i = 0;
      for (j = 0; j < s->vcnt; j++) {
        i += s->vars[j];
        v[0][i] += vs1[0][i];
        v[1][i] += vs1[1][i];
        v[2][i] += vs1[2][i];
      }
      i = 0;
      if (op == SV_ADD) {
        for (j = 0; j < s2->vcnt; j++) {
          i += s2->vars[j];
          v[0][i] += vs2[0][i];
          v[1][i] += vs2[1][i];
          v[2][i] += vs2[2][i];
        }
      } else {
        for (j = 0; j < s2->vcnt; j++) {
          i += s2->vars[j];
          v[0][i] -= vs2[0][i];
          v[1][i] -= vs2[1][i];
          v[2][i] -= vs2[2][i];
        }
      }
#endif
    } else if (s->flags) {
      // only s has data
      bcopy(vs1[0], v[0], n * sizeof(double));
      bcopy(vs1[1], v[1], n * sizeof(double));
      bcopy(vs1[2], v[2], n * sizeof(double));
    } else if (s2->flags) {
      if (op == SV_ADD) {
        bcopy(vs2[0], v[0], n * sizeof(double));
        bcopy(vs2[1], v[1], n * sizeof(double));
        bcopy(vs2[2], v[2], n * sizeof(double));
      } else {
        i = 0;
        for (j = 0; j < vcnt; j++) {
          i += vars[j];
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
#if DYNO_SVAL_CHECKS
  if (!checkFlags()) return;
#endif

  if (s->dirty) s->eval(onlyConst);

  int i, j;

  if (onlyConst) {
    if (flags[0]) {
      v[0][0] = d[0] * sv[0][0] + d[1] * sv[1][0] + d[2] * sv[2][0];
      v[1][0] = d[3] * sv[0][0] + d[4] * sv[1][0] + d[5] * sv[2][0];
      v[2][0] = d[6] * sv[0][0] + d[7] * sv[1][0] + d[8] * sv[2][0];
    }
  } else {
    i = 0;
    for (j = 0; j < vcnt; j++) {
      i += vars[j];
      v[0][i] = d[0] * sv[0][i] + d[1] * sv[1][i] + d[2] * sv[2][i];
      v[1][i] = d[3] * sv[0][i] + d[4] * sv[1][i] + d[5] * sv[2][i];
      v[2][i] = d[6] * sv[0][i] + d[7] * sv[1][i] + d[8] * sv[2][i];
    }
  }
  dirty = 0;
}

void svDotProduct::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" . <%g %g %g>)", (*t)(0), (*t)(1), (*t)(2));
}

void svMultOp1::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" * %g)", *d);
}

void svMultOp2::printExpr(void) {
  logPrintf("(");
  logPrintf("(<%g %g %g> * ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(")");
}

void svDivOp::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" / %g)", *d);
}

void svTripleCP::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" x <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleRevCP::printExpr(void) {
  logPrintf("(");
  logPrintf("<%g %g %g> x ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(")");
}

void svTripleAdd::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" + <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleSub::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" - <%g %g %g>", (*t)(0), (*t)(1), (*t)(2));
  logPrintf(")");
}

void svTripleRevSub::printExpr(void) {
  logPrintf("(");
  logPrintf("<%g %g %g> - ", (*t)(0), (*t)(1), (*t)(2));
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(")");
}

void svTripleBinOp2::printExpr(void) {
  logPrintf("(");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(" %c ", op == SV_ADD ? '+' : '-');
  if (s2->name)
    s2->printName();
  else
    s2->printExpr();
  logPrintf(")");
}

void svTripleMatrixMult::printExpr(void) {
  logPrintf("(m * ");
  if (s->name)
    s->printName();
  else
    s->printExpr();
  logPrintf(")");
}
