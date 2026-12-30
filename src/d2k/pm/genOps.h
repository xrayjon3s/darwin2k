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
//   $Id: genOps.h,v 1.1 2002/01/30 18:05:14 xrayjones Exp $
//
// Change history:
//   $Log: genOps.h,v $
//   Revision 1.1  2002/01/30 18:05:14  xrayjones
//   Added genOps
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCgenOps_h
#define INCgenOps_h

#ifdef D2K_INTERNAL
#include <configuration.h>
#else
#include <darwin2k/configuration.h>
#endif

class componentDB;

class genModuleDB {
 public:
  std::vector<std::unique_ptr<module>> tools, disallowedTools;
  std::vector<std::unique_ptr<module>> links, disallowedLinks;
  std::vector<std::unique_ptr<module>> joints, disallowedJoints;
  std::vector<std::unique_ptr<module>> bases, disallowedBases;

 public:
  genModuleDB(void);
  ~genModuleDB(void);

  void addAllModules(void);
  void addModule(std::unique_ptr<module> m);
  void setModuleStatus(module *m, int allowed);
  int readModuleFile(const char *filename, const componentDB *compDB);

  int numLinks(void) { return isize(links); }
  int numJoints(void) { return isize(joints); }
  int numTools(void) { return isize(tools); }
  int numBases(void) { return isize(bases); }
  int numModules(module::subType);

  module *getModule(module::subType t, int i);
  module *getLink(int i) { return links[i].get(); }
  module *getJoint(int i) { return joints[i].get(); }
  toolModule *getTool(int i) { return (toolModule *)(tools[i].get()); }
  baseModule *getBase(int i) { return (baseModule *)(bases[i].get()); }
};

extern genModuleDB theModuleDB;

//////////////////////////////////////////////////////////////////////
//
//  geneticOp - base class for genetic operators.  apply() creates
//    a new configuration from the supplied configuration(s) (in args).
//
//////////////////////////////////////////////////////////////////////
class geneticOp : public synObject {
 public:
  double prob, baseProb;

 protected:
  geneticOp(void) {}
  geneticOp(double p) { prob = baseProb = p; }

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(geneticOp);
  DECLARE_PARENT_CLASS(synObject);

  virtual int numArgs(void) { return 1; }
  virtual int numOffspring(void) { return 1; }
  /// Replaces the contents of offspring with new configurations made from the
  /// parents. It is empty afterwards if the operation was not possible.
  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring) {}
  virtual void setProbability(double p) { prob = baseProb = p; }
};

//////////////////////////////////////////////////////////////////////
//
//  paramMutationOp - genetic operator which simply mutates
//    non-const parameter values
//
//////////////////////////////////////////////////////////////////////
class paramMutationOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(paramMutationOp);
  DECLARE_PARENT_CLASS(geneticOp);

  paramMutationOp(void) : geneticOp() {}
  paramMutationOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  attachmentMutationOp - genetic operator which simply mutates
//    non-const attachment twist parameter values
//
//////////////////////////////////////////////////////////////////////
class attachmentMutationOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(attachmentMutationOp);
  DECLARE_PARENT_CLASS(geneticOp);

  attachmentMutationOp(void) : geneticOp() {}
  attachmentMutationOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  moduleReplacementOp - genetic operator that changes module types
//
//////////////////////////////////////////////////////////////////////
class moduleReplacementOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(moduleReplacementOp);
  DECLARE_PARENT_CLASS(geneticOp);

  moduleReplacementOp(void) : geneticOp() {}
  moduleReplacementOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  permutationOp - genetic operator that changes module types
//
//////////////////////////////////////////////////////////////////////
class permutationOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(permutationOp);
  DECLARE_PARENT_CLASS(geneticOp);

  permutationOp(void) : geneticOp() {}
  permutationOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  insertionOp - genetic operator that inserts link and joint modules
//    into a configuration
//
//////////////////////////////////////////////////////////////////////
class insertionOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(insertionOp);
  DECLARE_PARENT_CLASS(geneticOp);

  insertionOp(void) : geneticOp() {}
  insertionOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  deletionOp - genetic operator that removes non-terminal modules
//
//////////////////////////////////////////////////////////////////////
class deletionOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(deletionOp);
  DECLARE_PARENT_CLASS(geneticOp);

  deletionOp(void) : geneticOp() {}
  deletionOp(double p) : geneticOp(p) {}

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//////////////////////////////////////////////////////////////////////
//
//  crossoverOp - genetic operator that swaps subgraphs between two
//    configurations to create a new one
//
//////////////////////////////////////////////////////////////////////
class crossoverOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(crossoverOp);
  DECLARE_PARENT_CLASS(geneticOp);

  crossoverOp(void) : geneticOp() {}
  crossoverOp(double p) : geneticOp(p) {}

  virtual int numArgs(void) { return 2; }
  virtual int numOffspring(void) { return 2; }
  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
  std::unique_ptr<configuration> doCrossover(configuration *cfg,
                                             configuration *cfg2,
                                             attachment *crossover1,
                                             attachment *crossover2);
};

//////////////////////////////////////////////////////////////////////
//
//  paramCrossoverOp - genetic operator that swaps parameters between
//    compatible modules in two configurations
//
//////////////////////////////////////////////////////////////////////
class paramCrossoverOp : public geneticOp {
 public:
  MAKE_COVER_FUNCTIONS(paramCrossoverOp);
  DECLARE_PARENT_CLASS(geneticOp);

  paramCrossoverOp(void) : geneticOp() {}
  paramCrossoverOp(double p) : geneticOp(p) {}

  virtual int numArgs(void) { return 2; }
  virtual int numOffspring(void) { return 2; }
  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

class CPCrossoverOp : public crossoverOp {
 public:
  int fixSubgraphs;

  MAKE_COVER_FUNCTIONS(CPCrossoverOp);
  DECLARE_PARENT_CLASS(crossoverOp);

  CPCrossoverOp(void) : crossoverOp() { fixSubgraphs = 0; }
  CPCrossoverOp(double p) : crossoverOp(p) { fixSubgraphs = 0; }

  virtual void apply(const std::vector<configuration *> &parents,
                     std::vector<std::unique_ptr<configuration>> *offspring);
};

//
// miscellaneous functions used by various operators
//
int countSubgraphAttachments(configuration *cfg, int includeConstAtt,
                             int includeConstAng);
attachment *getAttachmentByNumber(configuration *cfg, int includeConstAtt,
                                  int includeConstAng, int attPt);
attachment *getRandomAttachment(configuration *cfg, int includeConstAtt,
                                int includeConstAng);
void printAttachment(attachment *att);
int growSubgraph(configuration *cfg1, configuration *cfg2, int root1, int root2,
                 int map1[], int map2[], constEnum constFlag = VAR);
int findLargestCommonSubgraph(configuration *cfg1, configuration *cfg2,
                              int &root1, int &root2);
void resetAttachmentFlags(configuration *cfg, constEnum oldVal);
int checkAttachmentFlags(configuration *cfg);

void doTaskParamXover(configuration *cfg1, configuration *cfg2);
void matchParameterRanges(param *p1, param *p2);

#endif /* INCgenOps_h */
