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
//######################################################################


/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCsvals_h
#define INCsvals_h

// change the value of DYNO_SVAL_DEBUG to 1 if you want debugging checks
// enabled (a bunch of printfs and a slight performance hit) or 0 if not
#define DYNO_SVAL_DEBUG 0   

class triple;
class matrix;
class ptrList;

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
  friend svTripleResult;
protected:
  virtual ~svAtom(void) { if (flags && myMem) delete [] flags; }
  int refCnt;
  svAtom &operator=(svAtom &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }

public:
  int n, max, dirty, myMem;
  const char *name;
  char *flags;

  svAtom(void) { refCnt = 0; dirty = 1; name = NULL; flags = NULL; }

  int numRefs(void) { return refCnt; }
  void ref(void) { refCnt++; }
  void unref(void) { 
    if (--refCnt <= 0) {
#if DYNO_SVAL_DEBUG
      if (name) logPrintf(" %s", name);
      else logPrintf(" <%p>", this);
      logPrintf("->refCnt = %d\n", refCnt);
#endif
      delete this; 
    }
  }

  virtual void eval(int onlyConst = 0) { dirty = 0; }
  virtual int updateFlags(void) { dirty = 0; return 1; }
  virtual int resize(int newSize) = 0; // returns 1 if array pointers changed

  virtual void printVal(void) { 
    logPrintf("error: no printVal() method.\n");
  }
  virtual void printExpr(void) {
    printVal();
  }

  void printFlags(void) {
    logPrintf("%s flags [myMem = %d]: ", name, myMem);
    if (!flags) {
      logPrintf("<nil>");
    } else {
      for (int i = 0; i < n; i++) {
	logPrintf("%d", flags[i]);
      }
    }
    logPrintf("\n");
  }

  void printDirty(void) {
    logPrintf("%s dirty = %d\n", name, dirty);
  }

  void printName(void) { 
    if (name) logPrintf(" %s ", name);
    else logPrintf(" %p ", this);
  }

  void print(int printValue = 0) {
    printName();
    logPrintf(" = ");
    if (printValue) printVal();
    else printExpr();
    logPrintf("\n");
  }
  virtual void setDirtyFlag(void) { dirty = 1; }

  void clearFlags(void) { if (flags) bzero(flags, n*sizeof(char)); }
  void copyFlags(svAtom *s) {
    if (s->flags) bcopy(s->flags, flags, n*sizeof(char));
    else bzero(flags, n*sizeof(char));
  }
  void unionFlags(svAtom *s) {
    if (!s->flags) return;
    for (int i = 0; i < n; i++) {
      if (s->flags[i]) flags[i] = 1;
    }
  }
  void checkFlags(void) {
    int i;
    for (i = 0; i < n; i++) {
      if (flags && flags[i]) break;
    }
    if (i == n) {
      printName();
      logPrintf(" - no flags set!\n");
    }
  }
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
    } else logPrintf("  s = NULL\n");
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
  svScalar &operator=(svScalar &other) {
    // this method is defined as protected to prevent users from calling
    // it. we're defining it in the first place so that the default
    // memcpy() won't be called
    return *this;
  }

public:
  double *v;  // v[0] is the scalar component

  svScalar(int N = 0);

  inline void set(double d);
  inline void clear(void);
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
  svTriple &operator=(svTriple &other) { 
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

  virtual void setDirtyFlag(void) { 
    dirty = 1; 
    setDirtyFlag2(this, s, 1);
  }
  svScalarOp &operator=(svScalarOp &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }


protected:
  ~svScalarOp(void) { 
    if (s) {
#if DYNO_SVAL_DEBUG
      if (svalVerboseLevel >= SO_INFO) {
	logPrintf("svScalarOp: "); printName();
	logPrintf("\nunref'ing "); s->printName();
	logPrintf("\n");
      }
#endif
      s->unref(); 
    }
  }

  virtual int updateFlags(void) {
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
      return retval;
    }
    copyFlags(s);
    return 1;
  }

  virtual int resize(int newSize) {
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
  svAtom *s;   // child expr
  svTripleOp(int n) : svTriple(n) {}

  virtual void setDirtyFlag(void) { 
    dirty = 1; 
    setDirtyFlag2(this, s, 1);
  }
  svTripleOp &operator=(svTripleOp &other) {
    // this is here to *prevent* copies from happening.
    return *this;
  }

protected:
  ~svTripleOp(void) { 
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svTripleOp: ");
      if (name) logPrintf("%s ", name);
      else logPrintf("%p ", this);
      logPrintf("unref'ing %s\n", s->name ? s->name : "<no name>");
#endif
      s->unref(); 
    }
  }

  virtual int updateFlags(void) {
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
      return retval;
    }
    copyFlags(s);
    return 1;
  }

  virtual int resize(int newSize) {
    if (s && s->n != newSize) {
      s->resize(newSize);
    }
    return svTriple::resize(newSize);
  }
};

//######################################################################
/// stores results from svScalarOps
class svScalarResult : public svScalarOp {
public:
  svScalarResult(int N = 0) : svScalarOp(0) {
    s = NULL; myMem = 0; max = n = N;
  }

  virtual void eval(int onlyConst = 0) { if (s && s->dirty) s->eval(); dirty = 0; }
  virtual void printExpr(void);

  svScalarResult &operator=(svScalar &other) {
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svScalarResult::operator=: uref'ing %s\n",
	     s->name ? s->name : "<no name>");
#endif
      s->unref(); 
    }
    s = &other; s->ref(); v = other.v; flags = other.flags;
    return *this;
  }

  svScalarResult &operator=(int zero) {
    if (s) {
#if DYNO_SVAL_DEBUG
      logPrintf("svScalarResult::operator=: uref'ing %s\n",
	     s->name ? s->name : "<no name>");
#endif
      s->unref(); 
    }
    s = NULL; myMem = 0; max = n = 0;
    return *this;
  }

  virtual int updateFlags(void) { 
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
    if (s) flags = s->flags;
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
  ptrList *p;     // svTriples to be summed
  ptrList *signs; // for p
  int sign;       // for s; 1 = +, 0 = -

  svTripleResult(int N = 0) : svTripleOp(0) {
    s = NULL; p = NULL; max = n = N; signs = NULL;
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
  virtual int isSet(void) const { 
    return (s != NULL || (p != NULL && p->n > 0)); 
  }
};


//######################################################################
/// adds an svScalar and a double
class svScalarAddition : public svScalarOp {
public:
  double *d;
  int sign;  // for S; 1 = plus, 0 = minus

  svScalarAddition(svScalar *S, double *D, int Sign) : svScalarOp(S->n) { 
    s = S; d = D; s->ref();
    copyFlags(s);
    flags[0] = 1;
    if (Sign) sign = 1;
    else sign = 0;
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);

  virtual int updateFlags(void) {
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
    return 1;
  }
};

//######################################################################
/// adds two svScalars
class svScalarAddition2 : public svScalarOp {
protected:
  ~svScalarAddition2(void) { 
#if DYNO_SVAL_DEBUG
    logPrintf("svScalarAddition2: ");
    if (name) logPrintf("%s ", name);
    else logPrintf("%p ", this);
    logPrintf("unref'ing %s\n", s2->name ? s2->name : "<no name>");
#endif
    s2->unref(); 
  }
      
public:
  svScalar *s2;

  svScalarAddition2(svScalar *S, svScalar *S2) : svScalarOp(S->n) { 
    s = S; s2 = S2; s->ref(); s2->ref();
    copyFlags(s);
    unionFlags(s2);
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual void setDirtyFlag(void) { 
    dirty = 1; 
    setDirtyFlag2(this, s, 1);
    setDirtyFlag2(this, s2, 1);
  }
  virtual int updateFlags(void) {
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

    return retval;
  }

  virtual int resize(int newSize) {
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

  svScalarMultiplication(svScalar *S, double *D) : svScalarOp(S->n) { 
    s = S; d = D; s->ref();
    copyFlags(s);
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// takes the dot product of an svTriple and a triple
class svDotProduct : public svScalarOp {
public:
  triple *t;

  svDotProduct(svTriple *S, triple *T) : svScalarOp(S->n) { 
    s = S; t = T; s->ref();
    copyFlags(s);
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// multiplies an svTriple by a double
class svMultOp1 : public svTripleOp {
public:
  double *d;

  svMultOp1(svTriple *S, double *D) : svTripleOp(S->n) { 
    s = S; d = D; s->ref(); 
    copyFlags(s);
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// multiplies a triple by an svScalar
class svMultOp2 : public svTripleOp {
public:
  triple *t;

  svMultOp2(triple *T, svScalar *S) : svTripleOp(S->n) { 
    t = T; s = S; s->ref();
    copyFlags(s);
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

//######################################################################
/// divides an svTriple by a double
class svDivOp : public svTripleOp {
public:
  double *d;

  svDivOp(svTriple *S, double *D) : svTripleOp(S->n) { 
    s = S; d = D; s->ref(); 
    copyFlags(s);
  }
  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

enum svOpEnum {SV_ADD, SV_SUB, SV_REV_SUB, SV_CP, SV_REV_CP };

//######################################################################
/// base class for operators that have on svTriple and one triple as arguments
class svTripleBinOp : public svTripleOp {
public:
  triple *t;

  svTripleBinOp(svTriple *S, triple *T) : svTripleOp(S->n) { 
    t = T; s = S; s->ref();
    copyFlags(s);
  }
};

/// computes the cross product of one svTriple and one triple
class svTripleCP : public svTripleBinOp {
public:

  svTripleCP(svTriple *S, triple *T) : svTripleBinOp(S, T) { }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

/// computes the left-handed cross product of one svTriple and one triple
class svTripleRevCP : public svTripleBinOp {
public:

  svTripleRevCP(svTriple *S, triple *T) : svTripleBinOp(S, T) { }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

/// adds one svTriple to one triple
class svTripleAdd : public svTripleBinOp {
public:

  svTripleAdd(svTriple *S, triple *T) : svTripleBinOp(S, T) { 
    flags[0] = 1;
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    return retval;
  }
};

/// subtracts one triple from one svTriple
class svTripleSub : public svTripleBinOp {
public:

  svTripleSub(svTriple *S, triple *T) : svTripleBinOp(S, T) { 
    flags[0] = 1;
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    return retval;
  }
};

/// subtracts one svTriple from one triple
class svTripleRevSub : public svTripleBinOp {
public:

  svTripleRevSub(svTriple *S, triple *T) : svTripleBinOp(S, T) {
    flags[0] = 1;
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual int updateFlags(void) {
    int retval = svTripleBinOp::updateFlags();
    flags[0] = 1;
    return retval;
  }
};


//######################################################################
/// computes the sum or difference of two s-vals
class svTripleBinOp2 : public svTripleOp {
protected:
  ~svTripleBinOp2(void) { 
#if DYNO_SVAL_DEBUG
    logPrintf("svTripleBinOp2: ");
    if (name) logPrintf("%s ", name);
    else logPrintf("%p ", this);
    logPrintf("unref'ing %s\n", s2->name ? s2->name : "<no name>");
#endif
    s2->unref(); 
  }
      

public:
  svTriple *s2;
  svOpEnum op;

  svTripleBinOp2(svOpEnum Op, svTriple *A, svTriple *B) : svTripleOp(B->n) { 
    op = Op; s = A; s2 = B; s->ref(); s2->ref();
    computeFlags();
  }
  

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
  virtual void setDirtyFlag(void) { 
    dirty = 1; 
    setDirtyFlag2(this, s, 1);
    setDirtyFlag2(this, s2, 1);
  }
  void computeFlags(void);

  virtual int updateFlags(void) {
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
    computeFlags();
    return retval;
  }

  virtual int resize(int newSize) {
    if (s && s->n != newSize) s->resize(newSize);
    if (s2 && s2->n != newSize) s2->resize(newSize);
    return svTriple::resize(newSize);
  }
};

//######################################################################
/// multiplies a 3x3 matrix by an svTriple
class svTripleMatrixMult : public svTripleOp {
public:
  matrix *m;

  svTripleMatrixMult(matrix *M, svTriple *S) : svTripleOp(S->n) { 
    s = S; m = M; s->ref();
    copyFlags(s);
  }

  virtual void eval(int onlyConst = 0);
  virtual void printExpr(void);
};

#if 0
//######################################################################
//
//  svContext
//
//  some notes on indices: joints run from 0 to n; links from 0 to n+1.
//  joint i is before link i+1 in the chain (i.e. link 0 is the base,
//  then joint 0, then link i+1...)
//
//######################################################################
class svContext {
public:
  int nj;
  int dim, max;
  int numEndPoints;
  svTripleResult **F, **N, **f, **n;             // i -> link[i] (joint[i-1])
  svTripleResult **vDot, **vcDot, **omegaDot;    // i -> link[i]
  svScalarResult **torque;                       // i -> joint[i] (link[i+1])
  svScalar **thetaDotDot;
  svTripleResult **toolTorqueSum,           
    **toolForceSum;    
  svTripleResult **toolTorque,           
    **toolForce;    
  svTripleResult **payloadTorque, 
    **payloadForce;
  svTriple **appliedForce,
    **appliedTorque;
  svTriple *baseAcceleration,     // from parent chain
    *baseOmegaDot; 
  svMultOp1 **payloadMA;
  svTripleMatrixMult **payloadIW;

  double *damping;                // i -> joint[i]
  double *thetaDot;               // i -> joint[i]
  double *actI;                   // i -> joint[i]
  triple *omega;                  // i -> link[i]
  triple *vDotTerms, *vcDotTerms, *omegaDotTerms;  // [i] -> link[i]
  triple *inertialGunk;                            // [i] -> link[i]
  triple *pc, *p;                        // pc[i], p[i] -> link [i]
  triple *v1;
  triple *endPtPos, *endPtGunk, *endPtGunk2; // all indexed by endpoint
  triple *plMass;
  matrix **plI;
  int *toolFlags; // toolFlags[i]: bit 0 = use payload, bit 1 = applied force

  svContext(int numLinks, int totalJoints, int numEndPoints);
  ~svContext(void);
  
  void setNames(void);
  void freeNames(void);
  void print(int printValue = 0);
  void printFlags(void);
  void printDirty(void);
  void printCollapsed(vector &acc, int addConst = 1);
  void eval(int onlyConst = 0, int *evalFlag = NULL);
  void setDirtyFlags(void);
  void resize(int newSize);
  int updateFlags(void);
};

class svBaseContext {
public:
  int nj;
  int numBaseChains;
  svTripleResult *F;
  svTripleResult *N; 
  svTripleResult *f; 
  svTripleResult *n;
  svTripleResult *chainForceSum;
  svTripleResult *chainTorqueSum;
  svTriple *xDotDot, *thetaDotDot;                      
  svTripleResult *vDot, *omegaDot;                      
  svTripleResult **chainAcceleration;                   // indexed by chain
  svTripleResult **chainTorque, **chainForce;           // indexed by chain
  svTriple *baseAcceleration, *baseOmegaDot;            // for entire robot

  double m;
  matrix *I;
  triple inertialGunk;
  triple xDot, omega;
  triple com;
  triple *chainPos;            // pos'n of 1st joint, indexed by chain
  triple *chainAccelTerms;     // acc of 1st joint, indexed by chain

  svBaseContext(int numDOF, int totalDOF, int numBaseChains);
  ~svBaseContext(void);
  
  void setNames(void);
  void freeNames(void);
  void print(int printValue = 0);
  void printFlags(void);
  void printDirty(void);
  void printCollapsed(vector &acc, int addConst = 1);
  void eval(int onlyConst = 0);
  void setDirtyFlags(void);
  void resize(int newSize);
  int updateFlags(void);
};
#endif

#endif /* INCsvals_h */

