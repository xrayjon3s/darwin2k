//######################################################################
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
//   $Id: dynoSvals.h,v 1.20 2003/02/12 01:44:07 xrayjones Exp $
//
// Change history:
//   $Log: dynoSvals.h,v $
//   Revision 1.20  2003/02/12 01:44:07  xrayjones
//   Added dependent include files
//
//   Revision 1.19  2003/02/12 01:04:45  xrayjones
//   Added dependent include files
//
//   Revision 1.18  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.17  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCsvals_h
#define INCsvals_h

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/** @name dynoSvals.h
 * @memo s-val classes and operators
 * @doc s-val classes and operators
 */

//@{

/** Determines whether debugging checks for s-vals are used.
 * change the value of DYNO_SVAL_DEBUG to 1 if you want debugging checks
 * enabled (a bunch of printfs and a slight performance hit) or 0 if not
 */
#define DYNO_SVAL_DEBUG 0

#ifdef D2K_INTERNAL
#include <matrix.h>
#include <containers.h>
#else
#include <darwin2k/matrix.h>
#include <darwin2k/containers.h>
#endif

//######################################################################
//
// svAtom
//
// notes: flags[] and each svAtom's values should be initialized to zero.
//
//######################################################################

/** The base class for s-vals.  S-vals, short for "separated values",
 * are a simple symbolic representation for dynamic equations.
 * You will most likely be using s-vals when creating new joint or constraint
 * types; otherwise, you can ignore them.<p>
 * One of the key steps in dynamic simulation is to compute the
 * acceleration of a mechanism's degrees of freedom.  To do this, the
 * equations can be organized in the form:
 * <pre>
   T = M*acc + V
 </pre>
 * where T is a torque vector for the mechanism's degrees of freedom, M
 * is a symmetric positive definite mass matrix for the mechanism, acc is
 * the vector of accelerations for each degree of freedom, and V is a
 * vector containing all terms that do not depend on joint accelerations.
 * s-vals allow M and V to be computed by keeping the multipliers for
 * each DOF acceleration variable separate.  Put another way, an s-val is
 * a linear combination of joint acceleration variables plus a constant
 * term.  The important things to keep in mind are: <ul>
 * <li> in C++, s-val arithmetic looks pretty similar to normal arithmetic
 * due to the use of operator overloading
 * <li> The coefficients for the sval for the i'th DOF's torque equation
 * for the i'th row of M and the i'th entry in V
 * </ul>
 * In practice, you only need to worry about the first of these two
 * points since the latter is taken care of by dyno.  As mentioned earlier,
 * you will normally not need to know anything about s-vals unless you're
 * creating new joint or constraint types.  For the case of joints,
 * you need to create an equation (using s-vals) that describes the
 * torque required to cause a given acceleration of the joint.  For
 * constraints, you need to create an equation that describes the
 * acceleration of the constraint as a function of the mechanism's
 * joint accelerations.  It's best to look at joint::createEquations()
 * and constraint::createConstraintEquations() for examples of s-val
 * use.  There are, however, some important rules for s-val equations that
 * should be mentioned here: <ul>
 * <li> You can only create s-vals with the new operator.  This is required
 * for reference counting, since a single s-val is often part of
 * many expressions and must only be freed once no other s-vals reference
 * it.
 * <li> There are no s-val operators that result in a multiplication of
 * acceleration variables.  The reason for this is simple: in the dynamics
 * equations there are never products of acceleration variables, so
 * there should never be a case where acceleration variables get multiplied
 * in an s-val equation.
 * <li> When allocating an s-val, you may need to supply the size of the
 * s-val; this is mostly easily had by just accessing an existing s-val's
 * 'n' member.
 * </ul>
 * <p>
 * There are a number of arithmetic operators overloaded for s-vals; they
 * are defined in dynoSvOps.h.
 */
class svAtom {
  friend class svTripleResult;

 protected:
  inline virtual ~svAtom(void) {
    if (myMem) {
      if (flags) delete[] flags;
      if (vars) delete[] vars;
    }
  }
  int refCnt;
  inline svAtom &operator=(svAtom &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }

 public:
  /// number of elements in the s-vals; equal to system DOFs + 1
  int n;
  int max;
  int dirty;
  int myMem;
  int vcnt;
  const char *name;
  char *flags;
  int *vars;

  inline svAtom(void) {
    refCnt = 0;
    dirty = 1;
    name = NULL;
    flags = NULL;
    vars = NULL;
    vcnt = 0;
  }

  inline int numRefs(void) { return refCnt; }
  inline void ref(void) { refCnt++; }
  inline void unref(void) {
    if (--refCnt <= 0) {
#if DYNO_SVAL_DEBUG
      if (name)
        logPrintf(" %s", name);
      else
        logPrintf(" <%p>", this);
      logPrintf("->refCnt = %d\n", refCnt);
#endif
      delete this;
    }
  }

  inline virtual void eval(int onlyConst = 0) { dirty = 0; }
  inline virtual int updateFlags(void) {
    dirty = 0;
    computeVars();
    return 1;
  }
  virtual int resize(int newSize) = 0;  // returns 1 if array pointers changed
  virtual int computeVars(void);

  virtual void printVal(void) { logPrintf("error: no printVal() method.\n"); }
  virtual void printExpr(void) { printVal(); }

  void printFlags(void) {
    logPrintf("%s flags [myMem = %d]: ", name, myMem);
    if (!flags) {
      logPrintf("<nil>");
    } else {
      int i;
      for (i = 0; i < n; i++) {
        logPrintf("%d", flags[i]);
      }
      logPrintf("\n   vars: ");
      for (i = 0; i < vcnt; i++) {
        logPrintf("%d ", vars[i]);
      }
      logPrintf("\n   sums: ");
      int j = 0;
      for (i = 0; i < vcnt; i++) {
        j += vars[i];
        logPrintf("%d ", j);
      }
    }
    logPrintf("\n");
  }

  void printDirty(void) { logPrintf("%s dirty = %d\n", name, dirty); }

  void printName(void) {
    if (name)
      logPrintf(" %s ", name);
    else
      logPrintf(" %p ", this);
  }

  void print(int printValue = 0) {
    printName();
    logPrintf(" = ");
    if (printValue)
      printVal();
    else
      printExpr();
    logPrintf("\n");
  }
  virtual void setDirtyFlag(void) { dirty = 1; }

  inline void clearFlags(void) {
    if (flags) {
      bzero(flags, n * sizeof(char));
      vars[0] = -1;
      vcnt = 0;
    }
  }
  inline void copyFlags(svAtom *s) {
    if (s->flags)
      bcopy(s->flags, flags, n * sizeof(char));
    else
      bzero(flags, n * sizeof(char));
  }
  inline void unionFlags(svAtom *s) {
    if (!s->flags) return;
    for (int i = 0; i < n; i++) {
      if (s->flags[i]) flags[i] = 1;
    }
  }
  int checkFlags(void);
};

inline int setDirtyFlag2(svAtom *parent, svAtom *s, int val) {
#if DYNO_SVAL_DEBUG
  if (svalVerboseLevel >= SO_DEBUG) {
    parent->printName();
    logPrintf(" -> ");
    if (s) {
      logPrintf("  %d s = ", s->dirty);
      s->printName();
      logPrintf("\n");
    } else
      logPrintf("  s = NULL\n");
  }
#endif
  if (s && s->dirty != val) s->setDirtyFlag();
  return 1;
}

inline void printDirty2(svAtom *s) {
  logPrintf("  ");
  if (s) {
    s->printDirty();
  } else {
    logPrintf("<nil>\n");
  }
}

//######################################################################
//
// svScalar
//
//######################################################################
/// a base class for scalar s-vals
class svScalar : public svAtom {
 protected:
  ~svScalar(void);
  inline svScalar &operator=(svScalar &other) {
    // this method is defined as protected to prevent users from calling
    // it. we're defining it in the first place so that the default
    // memcpy() won't be called
    return *this;
  }

 public:
  double *v;  // v[0] is the scalar component

  svScalar(int N = 0);

  void set(double d);
  void clear(void);
  virtual void printVal(void);
  virtual int resize(int newSize);
  double collapse(vector &acc, int addConst = 1);
  void printCollapsed(vector &acc, int addConst = 1) {
    printName();
    logPrintf(" = %g\n", collapse(acc, addConst));
  }
};

//######################################################################
//
// svTriple
//
//######################################################################
/// a base class for triple (3-element vector) s-vals
class svTriple : public svAtom {
 protected:
  ~svTriple(void);
  inline svTriple &operator=(svTriple &other) {
    // this is defined to prevent actual assignments, as we don't want
    // a bcopy to happen
    return *this;
  }

 public:
  double *v[3];

  svTriple(int N = 0);

  void set(const triple &t);
  void clear(void);
  virtual int resize(int newSize);
  virtual void printVal(void);
  triple collapse(vector &acc, int addConst = 1);
  void printCollapsed(vector &acc, int addConst = 1) {
    printName();
    logPrintf(" = ");
    triple t = collapse(acc, addConst);
    logPrintf("(%g %g %g)\n", t(0), t(1), t(2));
  }
};

//######################################################################
/// a base class for arithmetic opertors resulting in svScalars
class svScalarOp : public svScalar {
 public:
  svAtom *s;
  svScalarOp(int n) : svScalar(n) {}

  inline virtual void setDirtyFlag(void) {
    dirty = 1;
    setDirtyFlag2(this, s, 1);
  }
  inline svScalarOp &operator=(svScalarOp &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }

 protected:
  ~svScalarOp(void) {
    if (s) {
#if DYNO_SVAL_DEBUG
      if (svalVerboseLevel >= SO_INFO) {
        logPrintf("svScalarOp: ");
        printName();
        logPrintf("\nunref'ing ");
        s->printName();
        logPrintf("\n");
      }
#endif
      s->unref();
    }
  }

  inline virtual int updateFlags(void) {
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf(" svScalarOp::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;
    if (s && s->dirty) {
      int retval = s->updateFlags();
      copyFlags(s);
      computeVars();
      return retval;
    }
    copyFlags(s);
    computeVars();
    return 1;
  }

  inline virtual int resize(int newSize) {
    if (s && s->n != newSize) {
      s->resize(newSize);
    }
    return svScalar::resize(newSize);
  }
};

//######################################################################
/// a base class for arithmetic opertors resulting in svTriples
class svTripleOp : public svTriple {
 public:
  svAtom *s;  // child expr
  inline svTripleOp(int n) : svTriple(n) {}

  inline virtual void setDirtyFlag(void) {
    dirty = 1;
    setDirtyFlag2(this, s, 1);
  }
  inline svTripleOp &operator=(svTripleOp &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }

 protected:
  inline ~svTripleOp(void) {
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svTripleOp: ");
      if (name)
        logPrintf("%s ", name);
      else
        logPrintf("%p ", this);
      logPrintf("unref'ing %s\n", s->name ? s->name : "<no name>");
#endif
      s->unref();
    }
  }

  inline virtual int updateFlags(void) {
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf(" svTripleOp::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;
    if (s && s->dirty) {
      int retval = s->updateFlags();
      copyFlags(s);
      computeVars();
      return retval;
    }
    copyFlags(s);
    computeVars();
    return 1;
  }

  inline virtual int resize(int newSize) {
    int retval;
    if (s && s->n != newSize) {
      retval = s->resize(newSize);
    }
    retval |= svTriple::resize(newSize);
    return retval;
  }
};

//######################################################################
/// stores results from svScalarOps
class svScalarResult : public svScalarOp {
 public:
  svScalarResult(int N = 0) : svScalarOp(0) {
    s = NULL;
    myMem = 0;
    max = n = N;
  }

  inline virtual void eval(int onlyConst = 0) {
    if (s && s->dirty) s->eval();
    dirty = 0;
  }
  virtual void printExpr(void);

  inline svScalarResult &operator=(svScalar &other) {
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svScalarResult::operator=: uref'ing %s\n",
                s->name ? s->name : "<no name>");
#endif
      s->unref();
    }
    s = &other;
    s->ref();
    v = other.v;
    flags = other.flags;
    vars = other.vars;
    vcnt = other.vcnt;
    return *this;
  }

  inline svScalarResult &operator=(int zero) {
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svScalarResult::operator=: uref'ing %s\n",
                s->name ? s->name : "<no name>");
#endif
      s->unref();
    }
    s = NULL;
    myMem = 0;
    max = n = 0;
    flags = NULL;
    vars = NULL;
    vcnt = 0;
    return *this;
  }

  inline virtual int updateFlags(void) {
    int retval = 1;
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf(" svScalarResult::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;
    if (s && s->dirty) {
      s->updateFlags();
    }
    if (s) {
      flags = s->flags;
      vars = s->vars;
      vcnt = s->vcnt;
    }
    // computeVars();  removed 4/14
    return retval;
  }

  virtual int resize(int newSize);
};

//######################################################################
/** stores results from svTripleOps.  svTripleResults can also
 * compute the sum of multiple s-vals by using the += and -=
 * operators */
class svTripleResult : public svTripleOp {
 protected:
  ~svTripleResult(void);

 public:
  std::unique_ptr<std::vector<svAtom *>> p;  // svTriples to be summed
  std::unique_ptr<std::vector<int>> signs;   // for p
  int sign;                                  // for s; 1 = +, 0 = -

  inline svTripleResult(int N = 0) : svTripleOp(0) {
    s = NULL;
    max = n = N;
    myMem = 0;
  }

  virtual int set(svTriple *other);
  virtual int resize(int newSize);

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual void setDirtyFlag(void);

  svTripleResult &operator=(svTriple &other);
  svTripleResult &operator=(svTripleResult &other);

  svTripleResult &operator+=(svTriple &other);
  svTripleResult &operator-=(svTriple &other);

  int removeTerm(svTriple &other);
  void removeAll(void);

  virtual int updateFlags(void);
  inline virtual int isSet(void) const {
    return (s != NULL || (p != NULL && isize(*p) > 0));
  }
};

//######################################################################
/// adds an svScalar and a double
class svScalarAddition : public svScalarOp {
 public:
  double *d;
  int sign;  // for S; 1 = plus, 0 = minus

  inline svScalarAddition(svScalar *S, double *D, int Sign) : svScalarOp(S->n) {
    s = S;
    d = D;
    s->ref();
    copyFlags(s);
    flags[0] = 1;
    if (Sign)
      sign = 1;
    else
      sign = 0;
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);

  inline virtual int updateFlags(void) {
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf(" svScalarAddition::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;
    if (s && s->dirty) {
      s->updateFlags();
    }
    copyFlags(s);
    flags[0] = 1;
    computeVars();
    return 1;
  }
};

//######################################################################
/// adds two svScalars
class svScalarAddition2 : public svScalarOp {
 protected:
  inline ~svScalarAddition2(void) {
#if DYNO_SVAL_DEBUG
    logPrintf("svScalarAddition2: ");
    if (name)
      logPrintf("%s ", name);
    else
      logPrintf("%p ", this);
    logPrintf("unref'ing %s\n", s2->name ? s2->name : "<no name>");
#endif
    s2->unref();
  }

 public:
  svScalar *s2;

  inline svScalarAddition2(svScalar *S, svScalar *S2) : svScalarOp(S->n) {
    s = S;
    s2 = S2;
    s->ref();
    s2->ref();
    copyFlags(s);
    unionFlags(s2);
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  inline virtual void setDirtyFlag(void) {
    dirty = 1;
    setDirtyFlag2(this, s, 1);
    setDirtyFlag2(this, s2, 1);
  }
  inline virtual int updateFlags(void) {
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf("  svScalarAddition2::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
      printDirty2(s2);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;

    int retval = 1;
    if (s && s->dirty) retval = s->updateFlags();
    if (s2 && s2->dirty) retval &= s2->updateFlags();
    copyFlags(s);
    unionFlags(s2);
    computeVars();

    return retval;
  }

  inline virtual int resize(int newSize) {
    if (s && s->n != newSize) s->resize(newSize);
    if (s2 && s2->n != newSize) s2->resize(newSize);
    return svScalar::resize(newSize);
  }
};

//######################################################################
/// multiplies an svScalar by a double
class svScalarMultiplication : public svScalarOp {
 public:
  double *d;

  inline svScalarMultiplication(svScalar *S, double *D) : svScalarOp(S->n) {
    s = S;
    d = D;
    s->ref();
    copyFlags(s);
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// takes the dot product of an svTriple and a triple
class svDotProduct : public svScalarOp {
 public:
  triple *t;

  inline svDotProduct(svTriple *S, triple *T) : svScalarOp(S->n) {
    s = S;
    t = T;
    s->ref();
    copyFlags(s);
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// multiplies an svTriple by a double
class svMultOp1 : public svTripleOp {
 public:
  double *d;

  inline svMultOp1(svTriple *S, double *D) : svTripleOp(S->n) {
    s = S;
    d = D;
    s->ref();
    copyFlags(s);
    computeVars();
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// multiplies a triple by an svScalar
class svMultOp2 : public svTripleOp {
 public:
  triple *t;

  inline svMultOp2(triple *T, svScalar *S) : svTripleOp(S->n) {
    t = T;
    s = S;
    s->ref();
    copyFlags(s);
    computeVars();
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// divides an svTriple by a double
class svDivOp : public svTripleOp {
 public:
  double *d;

  inline svDivOp(svTriple *S, double *D) : svTripleOp(S->n) {
    s = S;
    d = D;
    s->ref();
    copyFlags(s);
    computeVars();
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

enum svOpEnum { SV_ADD, SV_SUB, SV_REV_SUB, SV_CP, SV_REV_CP };

//######################################################################
/// base class for operators that have on svTriple and one triple as arguments
class svTripleBinOp : public svTripleOp {
 public:
  triple *t;

  inline svTripleBinOp(svTriple *S, triple *T) : svTripleOp(S->n) {
    t = T;
    s = S;
    s->ref();
    copyFlags(s);
    computeVars();
  }
};

/// computes the cross product of one svTriple and one triple
class svTripleCP : public svTripleBinOp {
 public:
  inline svTripleCP(svTriple *S, triple *T) : svTripleBinOp(S, T) {}

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

/// computes the left-handed cross product of one svTriple and one triple
class svTripleRevCP : public svTripleBinOp {
 public:
  inline svTripleRevCP(svTriple *S, triple *T) : svTripleBinOp(S, T) {}

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

/// adds one svTriple to one triple
class svTripleAdd : public svTripleBinOp {
 public:
  inline svTripleAdd(svTriple *S, triple *T) : svTripleBinOp(S, T) {
    flags[0] = 1;
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  inline virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    computeVars();
    return retval;
  }
};

/// subtracts one triple from one svTriple
class svTripleSub : public svTripleBinOp {
 public:
  inline svTripleSub(svTriple *S, triple *T) : svTripleBinOp(S, T) {
    flags[0] = 1;
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  inline virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    computeVars();
    return retval;
  }
};

/// subtracts one svTriple from one triple
class svTripleRevSub : public svTripleBinOp {
 public:
  inline svTripleRevSub(svTriple *S, triple *T) : svTripleBinOp(S, T) {
    flags[0] = 1;
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  inline virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    computeVars();
    return retval;
  }
};

//######################################################################
/// computes the sum or difference of two s-vals
class svTripleBinOp2 : public svTripleOp {
 protected:
  inline ~svTripleBinOp2(void) {
#if DYNO_SVAL_DEBUG
    logPrintf("svTripleBinOp2: ");
    if (name)
      logPrintf("%s ", name);
    else
      logPrintf("%p ", this);
    logPrintf("unref'ing %s\n", s2->name ? s2->name : "<no name>");
#endif
    s2->unref();
  }

 public:
  svTriple *s2;
  svOpEnum op;

  inline svTripleBinOp2(svOpEnum Op, svTriple *A, svTriple *B)
      : svTripleOp(B->n) {
    op = Op;
    s = A;
    s2 = B;
    s->ref();
    s2->ref();
    computeFlagsAndVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  inline virtual void setDirtyFlag(void) {
    dirty = 1;
    setDirtyFlag2(this, s, 1);
    setDirtyFlag2(this, s2, 1);
  }
  void computeFlagsAndVars(void);

  inline virtual int updateFlags(void) {
#if DYNO_SVAL_DEBUG
    if (svalVerboseLevel >= SO_DEBUG) {
      printName();
      logPrintf("  svTripleBinOp2::updateFlags: dirty = %d\n", dirty);
      printDirty2(s);
      printDirty2(s2);
    }
#endif
    if (!dirty) return 1;
    dirty = 0;

    int retval = 1;
    if (s && s->dirty) retval = s->updateFlags();
    if (s2 && s2->dirty) retval &= s2->updateFlags();
    computeFlagsAndVars();
    return retval;
  }

  inline virtual int resize(int newSize) {
    if (s && s->n != newSize) s->resize(newSize);
    if (s2 && s2->n != newSize) s2->resize(newSize);
    return svTriple::resize(newSize);
  }
};

//######################################################################
/// multiplies a 3x3 matrix by an svTriple
class svTripleMatrixMult : public svTripleOp {
 public:
  const matrix3 *m;

  inline svTripleMatrixMult(const matrix3 *M, svTriple *S) : svTripleOp(S->n) {
    s = S;
    m = M;
    s->ref();
    copyFlags(s);
    computeVars();
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

inline svScalar &operator+(svScalar &a, double &b) {
  return *new svScalarAddition(&a, &b, 1);
}

inline svScalar &operator+(double &b, svScalar &a) {
  return *new svScalarAddition(&a, &b, 1);
}

inline svScalar &operator-(double &b, svScalar &a) {
  return *new svScalarAddition(&a, &b, 0);
}

inline svScalar &operator*(svScalar &a, double &b) {
  return *new svScalarMultiplication(&a, &b);
}

inline svScalar &operator*(double &b, svScalar &a) {
  return *new svScalarMultiplication(&a, &b);
}

inline svTriple &operator+(svTriple &a, triple &b) {
  return *new svTripleAdd(&a, &b);
}

inline svTriple &operator+(triple &b, svTriple &a) {
  return *new svTripleAdd(&a, &b);
}

inline svScalar &operator+(svScalar &a, svScalar &b) {
#ifdef USE_CHECKS
  if (a.n != b.n) {
    logError("mismatched dimensions in operator+(svScalar, svScalar)\n");
  }
#endif

  return *new svScalarAddition2(&a, &b);
}

inline svTriple &operator+(svTriple &a, svTriple &b) {
#ifdef USE_CHECKS
  if (a.n != b.n) {
    logError("mismatched dimensions in operator+(svTriple, svTriple)\n");
  }
#endif

  return *new svTripleBinOp2(SV_ADD, &a, &b);
}

inline svTriple &operator-(svTriple &a, svTriple &b) {
#ifdef USE_CHECKS
  if (a.n != b.n) {
    logError("mismatched dimensions in operator-(svTriple, svTriple)\n");
  }
#endif

  return *new svTripleBinOp2(SV_SUB, &a, &b);
}

inline svTriple &operator-(svTriple &a, triple &b) {
  return *new svTripleSub(&a, &b);
}

inline svTriple &operator-(triple &a, svTriple &b) {
  return *new svTripleRevSub(&b, &a);
}

inline svTriple &operator^(svTriple &a, triple &b) {
  return *new svTripleCP(&a, &b);
}

inline svTriple &operator^(triple &a, svTriple &b) {
  return *new svTripleRevCP(&b, &a);
}

inline svScalar &operator*(svTriple &a, triple &b) {
  return *new svDotProduct(&a, &b);
}

inline svScalar &operator*(triple &b, svTriple &a) {
  return *new svDotProduct(&a, &b);
}

// NOTE: reference to double
inline svTriple &operator*(svTriple &a, double &b) {
  return *new svMultOp1(&a, &b);
}

inline svTriple &operator*(double &b, svTriple &a) {
  return *new svMultOp1(&a, &b);
}

inline svTriple &operator*(double *b, svTriple &a) {
  return *new svMultOp1(&a, b);
}

inline svTriple &operator*(triple &a, svScalar &b) {
  return *new svMultOp2(&a, &b);
}

inline svTriple &operator*(svScalar &b, triple &a) {
  return *new svMultOp2(&a, &b);
}

// NOTE: reference to double
inline svTriple &operator/(svTriple &t, double &d) {
  return *new svDivOp(&t, &d);
}

// The result refers to m, so m must not be a temporary object.
inline svTriple &operator*(matrix3 &m, svTriple &t) {
  return *new svTripleMatrixMult(&m, &t);
}

inline svTriple &operator*(const matrix3 *m, svTriple &t) {
  return *new svTripleMatrixMult(m, &t);
}

//@}

#endif /* INCsvals_h */
