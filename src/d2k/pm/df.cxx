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
//   $Id: df.cxx,v 1.7 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: df.cxx,v $
//   Revision 1.7  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <df.h>
#include <log.h>
#include "df_grammar.h"

//////////////////////////////////////////////////////////////////////
//
// DF expressions & statements
//
//////////////////////////////////////////////////////////////////////

int mdfWeightAssignment::weightsInitialized = 0;
double *mdfWeightAssignment::weights = NULL;
std::vector<mdfExpr *> *mdfExpr::mdfEList = NULL;
std::vector<mdfStat *> *mdfStat::mdfStatList = NULL;
int dfStatement::nmetrics = -1;
const cfgRecord *dfStatement::cfg1 = NULL, *dfStatement::cfg2 = NULL;
dfStatement *dfStatement::theCDF = NULL;
dfStatement *dfStatement::theMDF = NULL;
dfStatement *dfStatement::theFDF = NULL;
populationDB *dfStatement::pdb = NULL;

void dfStatement::setContext(populationDB *PDB, int nm, const cfgRecord *c1,
                             const cfgRecord *c2) {
  pdb = PDB;
  nmetrics = nm;
  cfg1 = c1;
  cfg2 = c2;
}

double dfBinaryOp::getVal(void) {
  double temp;
  switch (op) {
      //////////////////////////////
      // numerical ops
      //////////////////////////////
    case '+':
      return arg1->getVal() + arg2->getVal();

    case '-':
      return arg1->getVal() - arg2->getVal();

    case '*':
      return arg1->getVal() * arg2->getVal();

    case '/':
      temp = arg2->getVal();
      if (temp != 0) {
        return arg1->getVal() / temp;
      } else {
        logError("dfBinaryOp::getVal");
        logPrintf("  divide by zero\n");
        print();
        return 1e6;
      }

      //////////////////////////////
      // logical ops
      //////////////////////////////
    case OR:
      return arg1->getVal() || arg2->getVal();

    case AND:
      return arg1->getVal() && arg2->getVal();

      //////////////////////////////
      // relational ops
      //////////////////////////////
    case LT:
      return arg1->getVal() < arg2->getVal();

    case GT:
      return arg1->getVal() > arg2->getVal();

    case LTE:
      return arg1->getVal() <= arg2->getVal();

    case GTE:
      return arg1->getVal() >= arg2->getVal();

    case EQ:
      return arg1->getVal() == arg2->getVal();

    case NE:
      return arg1->getVal() != arg2->getVal();
  }

  logError("dfBinaryOp::getVal()");
  logPrintf("  bad op %d (%c)\n", op, op);
  return 0;
}

void dfBinaryOp::print(void) {
  if (!arg1->isAtom()) logPrintf("(");
  arg1->print();
  if (!arg1->isAtom())
    logPrintf(") ");
  else
    logPrintf(" ");

  switch (op) {
    case '+':
    case '-':
    case '*':
    case '/':
      logPrintf("%c", op);
      break;

    case OR:
      logPrintf("||");
      break;

    case AND:
      logPrintf("&&");
      break;

    case LT:
      logPrintf("<");
      break;

    case GT:
      logPrintf(">");
      break;

    case LTE:
      logPrintf("<=");
      break;

    case GTE:
      logPrintf(">=");
      break;

    case EQ:
      logPrintf("==");
      break;

    case NE:
      logPrintf("!=");
      break;

    default:
      logPrintf("#op:%d#", op);
      break;
  }

  logPrintf(" ");
  if (!arg2->isAtom()) logPrintf("(");
  arg2->print();
  if (!arg2->isAtom()) logPrintf(")");
}

double dfUnaryOp::getVal(void) {
  switch (op) {
    case '-':
      return -(arg->getVal());

    case '!':
      return !(arg->getVal());

    case FABS:
      return fabs(arg->getVal());
  }

  logError("dfUnaryOp::getVal");
  logPrintf("  bad op = %d (%c)\n", op, op);
  abort();  // force core dump
  return 0;
}

void dfUnaryOp::print(void) {
  switch (op) {
    case '-':
      logPrintf("-");
      break;

    case '!':
      logPrintf("!");
      break;

    case FABS:
      logPrintf("fabs");
      break;
  }

  if (op == FABS || !arg->isAtom()) logPrintf("(");
  arg->print();
  if (op == FABS || !arg->isAtom()) logPrintf(")");
}

void dfDouble::print(void) { logPrintf("%g", dval); }

static void printIndent(int level) {
  for (; level > 0; level--) {
    logPrintf("  ");
  }
}

dfIf::dfIf(dfExpr *c, dfStatement *i, dfStatement *e) {
  cond = c;
  ifNode = i;
  elseNode = e;
  tok = IF;
}

int dfIf::fixNextPtrs(dfStatement *parentNext) {
  int retval = 0;

  if (!next) {
    if (!parentNext && !elseNode) {
      logError("dfIf::fixNextPtrs");
      logPrintf("  CDF/MDF must return a value.\n");
      logPrintf("  if() statement has no else and no next statement:\n");
      print();
      return 1;
    }
    next = parentNext;
  } else if (next) {
    retval += next->fixNextPtrs(NULL);
  }

  retval += ifNode->fixNextPtrs(next);
  if (elseNode) retval += elseNode->fixNextPtrs(next);
  return retval;
}

void dfIf::print(int level) {
  printIndent(level);
  logPrintf("if (", this);
  cond->print();
  logPrintf(") {\n");
  ifNode->print(level + 1);
  if (elseNode) {
    if (elseNode->tok == IF) {
      printIndent(level);
      logPrintf("} else ");
      elseNode->print(level);
    } else {
      printIndent(level);
      logPrintf("} else {\n");
      elseNode->print(level + 1);
      printIndent(level);
      logPrintf("}\n");
    }
  } else {
    printIndent(level);
    logPrintf("}\n", next);
  }

  if (next && (!parent || next != parent->next)) {
    next->print(level);
  }
}

//////////////////////////////////////////////////////////////////////
//
//  CDF-specific expressions & statements
//
//////////////////////////////////////////////////////////////////////

double cdfMetric::getVal(void) {
  if (whichCfg == 1) {
    return dfStatement::cfg1->fitness[whichMetric].raw;
  } else {
    return dfStatement::cfg2->fitness[whichMetric].raw;
  }
}

void cdfMetric::print(void) {
  logPrintf("cfg%d->metric[%d]", whichCfg, whichMetric);
}

cdfReturn::cdfReturn(int which) {
  index = which;
  tok = RETURN;
}

void cdfReturn::print(int level) {
  printIndent(level);
  logPrintf("return cfg%d;\n", index);
}

//////////////////////////////////////////////////////////////////////
//
//  MDF-specific expressions & statements
//
//////////////////////////////////////////////////////////////////////

mdfReturn::mdfReturn(int which) {
  index = which;
  tok = RETURN;
}

void mdfReturn::print(int level) {
  printIndent(level);
  logPrintf("return metric[%d];\n", index);
}

void mdfRandom::print(int level) {
  printIndent(level);
  logPrintf("return random(");

  if (p) {
    for (int i = 0; i < isize(*p); i++) {
      logPrintf("%.3f", prob(i));
      if (i < isize(*p) - 1) logPrintf(", ");
    }
  } else {
    for (int i = 0; i < dfStatement::nmetrics; i++) {
      logPrintf("%.3f", 1.0 / dfStatement::nmetrics);
      if (i < dfStatement::nmetrics) logPrintf(", ");
    }
  }
  logPrintf(");\n");
}

mdfRandom::mdfRandom(std::vector<double *> *P) {
  p = P;

  if (p) {
    // need to normalize probabilities
    double sum = 0.0;

    for (int i = 0; i < isize(*p); i++) {
      sum += prob(i);
    }
    if (sum) {
      for (int i = 0; i < isize(*p); i++) {
        prob(i) /= sum;
      }
    } else {
      delete p;
      p = NULL;
    }
  }
}

int mdfRandom::eval(void) {
  if (!p) return lrand48() % dfStatement::nmetrics;

  double r = drand48();
  double sum = 0.0;

  for (int i = 0; i < isize(*p); i++) {
    sum += prob(i);
    if (sum >= r) return i;
  }
  return isize(*p) - 1;
}

int mdfVariableRandom::eval(void) {
  if (!mdfWeightAssignment::weightsInitialized) {
    logError("mdfVariableRandome");
    logPrintf("  weights not set; returning random metric.\n");
    return lrand48() % dfStatement::nmetrics;
  }

  double total = 0;
  int i;
  for (i = 0; i < dfStatement::nmetrics; i++) {
    total += mdfWeightAssignment::weights[i];
  }

  double r = drand48() * total;
  double sum = 0.0;
  int retval = dfStatement::nmetrics - 1;

  for (i = 0; i < dfStatement::nmetrics; i++) {
    sum += mdfWeightAssignment::weights[i];
    if (sum >= r) {
      retval = i;
      break;
    }
  }

  mdfWeightAssignment::weightsInitialized = 0;
  return retval;
}

void mdfVariableRandom::print(int level) {
  printIndent(level);
  logPrintf("return random(weights);\n");
}

int mdfWeightAssignment::fixNextPtrs(dfStatement *parentNext) {
  if (!next) {
    if (!parentNext) {
      logError("mdfWeightAssignment::fixNextPtrs");
      logPrintf("  mdfWeightAssignment has no following statement.\n");
      return 1;
    }
    next = parentNext;
    return 0;
  }

  return next->fixNextPtrs(parentNext);
}

int mdfWeightAssignment::eval(void) {
  if (!weightsInitialized) {
    if (!weights) weights = new double[dfStatement::nmetrics];
    bzero(weights, dfStatement::nmetrics * sizeof(double));
    weightsInitialized = 1;
  }

  weights[index] = val->getVal();

  if (next)
    return next->eval();
  else {
    logError("mdfWeightAssignment::eval");
    logPrintf("  MDF does not return a value.\n");
    exit(-1);
  }
  return 0;
}

void mdfWeightAssignment::print(int level) {
  printIndent(level);
  logPrintf("weights[%d] = ", index);
  val->print();
  logPrintf(";\n");

  if (next && (!parent || next != parent->next)) {
    next->print(level);
  }
}

mdfStat::mdfStat(int Op, int Which) {
  if (!mdfStatList) mdfStatList = new std::vector<mdfStat *>;

  op = Op;
  index = Which;
  mdfEList->push_back(this);
  if (op != AVG_M) mdfStatList->push_back(this);
  numCfgs = 0;
  opsSinceUpdate = -1;
}

mdfStat::~mdfStat(void) {
  removeValue(*mdfEList, this);
  if (op != AVG_M) removeValue(*mdfStatList, this);
}

void mdfStat::updateMdfStats(void) {
  int i, j;
  const cfgRecord *cfg;
  mdfStat *stat;

  logPrintf("Updating %d mdfStats: \n", isize(*mdfStatList));
  cfg = dfStatement::pdb->getCfgRec(0);
  for (j = 0; j < isize(*mdfStatList); j++) {
    stat = (*mdfStatList)[j];
    stat->opsSinceUpdate = -1;
    logPrintf("[%d]:%g  ", j, stat->val);

    // set min/max to first cfgRec
    stat->val = cfg->fitness[stat->index].raw;
  }
  logPrintf("\n");

  for (i = 1; i < dfStatement::pdb->numCfgs(); i++) {
    cfg = dfStatement::pdb->getCfgRec(i);

    for (j = 0; j < isize(*mdfStatList); j++) {
      stat = (*mdfStatList)[j];

      double mval = cfg->fitness[stat->index].raw;

      if (stat->op == MIN_M && mval < stat->val ||
          stat->op == MAX_M && mval > stat->val)
        stat->val = mval;
    }
  }

  for (j = 0; j < isize(*mdfStatList); j++) {
    stat = (*mdfStatList)[j];
    logPrintf("[%d]:%g  ", j, stat->val);
  }
  logPrintf("\n");
  logPrintf("done.\n");
}

double mdfStat::getVal(void) {
  if (op == AVG_M) {
    if (numCfgs)
      return val / numCfgs;
    else
      return 0;
  }
  if (opsSinceUpdate > 10) {
    updateMdfStats();
  }
  return val;
}

void mdfStat::updateForAdd(const cfgRecord *cfg) {
  double mval = cfg->fitness[index].raw;

  numCfgs++;

  switch (op) {
    case MIN_M:
      if (mval <= val || numCfgs == 1) {
        val = mval;
        opsSinceUpdate = -1;
      } else if (opsSinceUpdate > 0)
        opsSinceUpdate++;
      break;
    case MAX_M:
      if (mval >= val || numCfgs == 1) {
        val = mval;
        opsSinceUpdate = -1;
      } else if (opsSinceUpdate > 0)
        opsSinceUpdate++;
      break;
    case AVG_M:
      val += mval;
      break;
  }
}

void mdfStat::updateForRemove(const cfgRecord *cfg) {
  double mval = cfg->fitness[index].raw;

  numCfgs--;

  switch (op) {
    case MIN_M:
    case MAX_M:
      if (mval == val && numCfgs > 0) {
        // removing the min/max cfg, so we'll want to search for the
        // true min/max soon;
        opsSinceUpdate = 1;
      }
      break;
    case AVG_M:
      val -= mval;
      break;
  }
}

void mdfStat::print(void) {
  switch (op) {
    case MIN_M:
      logPrintf("min[%d]", index);
      break;
    case MAX_M:
      logPrintf("max[%d]", index);
      break;
    case AVG_M:
      logPrintf("avg[%d]", index);
      break;
  }
}

void mdfFPC::updateForAdd(const cfgRecord *cfg) {
  double mval = cfg->fitness[index].raw;

  switch (op) {
    case EQ:
      if (mval == thresh) numPositive++;
      break;
    case NE:
      if (mval != thresh) numPositive++;
      break;
    case LT:
      if (mval < thresh) numPositive++;
      break;
    case GT:
      if (mval > thresh) numPositive++;
      break;
    case LTE:
      if (mval <= thresh) numPositive++;
      break;
    case GTE:
      if (mval >= thresh) numPositive++;
      break;
  }

  num++;
  val = numPositive / (double)num;
}

void mdfFPC::updateForRemove(const cfgRecord *cfg) {
  double mval = cfg->fitness[index].raw;

  switch (op) {
    case EQ:
      if (mval == thresh) numPositive--;
      break;
    case NE:
      if (mval != thresh) numPositive--;
      break;
    case LT:
      if (mval < thresh) numPositive--;
      break;
    case GT:
      if (mval > thresh) numPositive--;
      break;
    case LTE:
      if (mval <= thresh) numPositive--;
      break;
    case GTE:
      if (mval >= thresh) numPositive--;
      break;
  }

  num--;

  if (num)
    val = numPositive / (double)num;
  else
    val = 0;
}

void mdfFPC::print(void) {
  logPrintf("fpc(metric[%d] ", index);
  switch (op) {
    case EQ:
      logPrintf("==");
      break;
    case NE:
      logPrintf("!=");
      break;
    case LT:
      logPrintf("<");
      break;
    case GT:
      logPrintf(">");
      break;
    case LTE:
      logPrintf("<=");
      break;
    case GTE:
      logPrintf(">=");
      break;
  }
  logPrintf(" %g)", thresh);
}

//////////////////////////////////////////////////////////////////////
//
//  FDF-specific expressions & statements
//
//////////////////////////////////////////////////////////////////////

fdfReturn::fdfReturn(int retval) {
  val = retval;
  tok = RETURN;
}

void fdfReturn::print(int level) {
  printIndent(level);
  logPrintf("return %d;\n", val);
}

double fdfMetric::getVal(void) {
  return dfStatement::cfg1->fitness[whichMetric].raw;
}

void fdfMetric::print(void) { logPrintf("metric[%d]", whichMetric); }
