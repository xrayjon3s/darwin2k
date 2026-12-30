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
//   $Id: df.h,v 1.4 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: df.h,v $
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCdf_h
#define INCdf_h

#ifdef D2K_INTERNAL
#include <pm.h>
#else
#include <darwin2k/pm.h>
#endif

enum { BAD_MODE = -1, MDF_MODE = 0, CDF_MODE = 1, FDF_MODE = 2, REQ_MODE };

//////////////////////////////////////////////////////////////////////
//
// DF expressions
//
//////////////////////////////////////////////////////////////////////
class dfExpr {
 protected:
  dfExpr(void){};

 public:
  virtual int isAtom(void) = 0;
  virtual void print(void) = 0;
  virtual double getVal(void) = 0;
};

class dfBinaryOp : public dfExpr {
 public:
  int op;
  dfExpr *arg1, *arg2;

  dfBinaryOp(int Op, dfExpr *Arg1, dfExpr *Arg2) {
    op = Op;
    arg1 = Arg1;
    arg2 = Arg2;
  }

  virtual int isAtom(void) { return 0; }
  virtual double getVal(void);
  virtual void print(void);
};

class dfUnaryOp : public dfExpr {
 public:
  int op;
  dfExpr *arg;

  dfUnaryOp(int Op, dfExpr *Arg) {
    op = Op;
    arg = Arg;
  }

  virtual int isAtom(void) { return 0; }
  virtual double getVal(void);
  virtual void print(void);
};

class dfDouble : public dfExpr {
 public:
  double dval;

  dfDouble(double d) { dval = d; }

  virtual int isAtom(void) { return 1; }
  virtual double getVal(void) { return dval; }
  virtual void print(void);
};

//////////////////////////////////////////////////////////////////////
//
// DF statements
//
//////////////////////////////////////////////////////////////////////

class dfStatement {
 protected:
  dfStatement(void) {
    next = NULL;
    parent = NULL;
    tok = 0;
  }

 public:
  int tok;
  dfStatement *parent;
  dfStatement *next;
  static populationDB *pdb;
  static int nmetrics;
  static const cfgRecord *cfg1, *cfg2;

  static void setContext(populationDB *PDB, int nm, const cfgRecord *c1,
                         const cfgRecord *c2);
  static dfStatement *theCDF;
  static dfStatement *theMDF;
  static dfStatement *theFDF;

  virtual int eval(void) = 0;
  virtual void print(int level = 0) = 0;
  virtual int fixNextPtrs(dfStatement *parentNext) { return 0; }
};

class dfIf : public dfStatement {
 public:
  dfExpr *cond;
  dfStatement *ifNode;
  dfStatement *elseNode;

  dfIf(dfExpr *c, dfStatement *i, dfStatement *e);
  virtual int eval(void) {
    if (cond->getVal())
      return ifNode->eval();
    else if (elseNode)
      return elseNode->eval();
    else
      return next->eval();
  }
  virtual void print(int level = 0);
  virtual int fixNextPtrs(dfStatement *parentNext);
};

//////////////////////////////////////////////////////////////////////
//
//  CDF-specific expressions & statements
//
//////////////////////////////////////////////////////////////////////

class cdfMetric : public dfExpr {
 public:
  int whichCfg;
  int whichMetric;

  cdfMetric(int c, int m) {
    whichCfg = c;
    whichMetric = m;
  }

  virtual int isAtom(void) { return 1; }
  virtual double getVal(void);
  virtual void print(void);
};

class cdfReturn : public dfStatement {
 public:
  int index;

  cdfReturn(int which);
  virtual int eval(void) { return index; }
  virtual void print(int level = 0);
};

//////////////////////////////////////////////////////////////////////
//
//  MDF-specific expressions & statements
//
//////////////////////////////////////////////////////////////////////

class mdfReturn : public dfStatement {
 public:
  int index;

  mdfReturn(int which);
  virtual int eval(void) { return index; }
  virtual void print(int level = 0);
};

class mdfRandom : public dfStatement {
 public:
  std::vector<double *> *p;

  mdfRandom(std::vector<double *> *P = NULL);

  ~mdfRandom(void) { delete p; }

  virtual int eval(void);
  virtual void print(int level = 0);

  double &prob(int i) { return *(*p)[i]; }
};

class mdfVariableRandom : public dfStatement {
 public:
  virtual int eval(void);
  virtual void print(int level = 0);
};

class mdfWeightAssignment : public dfStatement {
 public:
  static int weightsInitialized;
  static std::vector<double> weights;
  int index;
  dfExpr *val;

  mdfWeightAssignment(int Index, dfExpr *Val) {
    index = Index;
    val = Val;
  }
  virtual int eval(void);
  virtual void print(int level = 0);
  virtual int fixNextPtrs(dfStatement *parentNext);
};

//////////////////////////////////////////////////////////////////////
//
// note: updateForAdd() and updateForRemove() should be called once for
//       time an instance of a cfg is added to the population.  So,
//       if a cfgRecord has n instances, call updateForAdd() (or Remove())
//       n times.
//
//////////////////////////////////////////////////////////////////////
class mdfExpr : public dfExpr {
 protected:
  mdfExpr(void) {
    if (!mdfEList) mdfEList = new std::vector<mdfExpr *>;
  };

 public:
  static std::vector<mdfExpr *> *mdfEList;
  virtual int isAtom(void) = 0;
  virtual void print(void) = 0;
  virtual double getVal(void) = 0;
  virtual void updateForAdd(const cfgRecord *cfg) = 0;
  virtual void updateForRemove(const cfgRecord *cfg) = 0;
};

class mdfStat : public mdfExpr {
 public:
  int numCfgs;         // used for average
  int opsSinceUpdate;  // used for min & max
  int index;
  int op;
  double val;
  static std::vector<mdfStat *> *mdfStatList;

  mdfStat(int Op, int Which);
  ~mdfStat(void);

  static void updateMdfStats(void);
  virtual int isAtom(void) { return 1; }
  virtual double getVal(void);
  virtual void print(void);
  virtual void updateForAdd(const cfgRecord *cfg);
  virtual void updateForRemove(const cfgRecord *cfg);
};

class mdfFPC : public mdfExpr {
 public:
  int numPositive, num;
  int index;
  int op;
  double thresh;
  double val;

  mdfFPC(int i, int o, double d) {
    index = i;
    op = o;
    thresh = d;
    mdfEList->push_back(this);
    numPositive = num = 0;
    val = 0;
  }

  ~mdfFPC(void) { removeValue(*mdfEList, this); }

  virtual int isAtom(void) { return 1; }
  virtual double getVal(void) { return val; }
  virtual void print(void);
  virtual void updateForAdd(const cfgRecord *cfg);
  virtual void updateForRemove(const cfgRecord *cfg);
};

//////////////////////////////////////////////////////////////////////
//
// FDF-specific stuff
//
//////////////////////////////////////////////////////////////////////

class fdfReturn : public dfStatement {
 public:
  int val;

  fdfReturn(int retval);
  virtual int eval(void) { return val; }
  virtual void print(int level = 0);
};

class fdfMetric : public dfExpr {
 public:
  int whichMetric;

  fdfMetric(int m) { whichMetric = m; }

  virtual int isAtom(void) { return 1; }
  virtual double getVal(void);
  virtual void print(void);
};

//////////////////////////////////////////////////////////////////////
//
//  public functions
//
//////////////////////////////////////////////////////////////////////

dfStatement *parseCdfFile(const char *filename);
dfStatement *parseMdfFile(const char *filename);
dfStatement *parseFdfFile(const char *filename);

#endif /* INCdf_h */
