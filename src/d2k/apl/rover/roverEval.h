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

#ifndef INCroverEval_h
#define INCroverEval_h

#ifdef D2K_INTERNAL
# include <evaluator.h>
#else
# include <darwin2k/evaluator.h>
#endif

class terrainParams {
public:
  int type;
  double w;
  double l;
  int nx;
  int ny;
  double flatHeight;
  double blendDist;
  double zorigin;

  union {
    // for flat terrain
    double h;
    struct {
      // for sinusoidal terrain
      double xWavelen, yWavelen;
      double xAmp, yAmp;
      double xPhase, yPhase;
      int funcMode;
    } s;
    struct {
      // for random terrain
      int nsamp;
      double exponent;
      double max;
    } r;
  };
};

//////////////////////////////////////////////////////////////////////
//
// roverEvaluator
//
// expects to find the following d2kComponents in the .p file:
//   - collisionDetector w/ label "terrainIntersector"
//   - collisionDetector w/ label "collisionDetector"
//   - a dynoSolver
//   - a terrainModel
//   - a terrainGenerator (optional)
//
//////////////////////////////////////////////////////////////////////
class roverEvaluator : public evaluator {
public:
  roverEvaluator(void);
  ~roverEvaluator(void);

  // parameters
  ptrList tparams;           // list of terrain parameters
  int addLimitConstraints;   // for dynamic simulation
  double gravity;
  quaternion initQ;
  triple initPos;
  vector initState;
  cdPolyhedronObstacle *o;
  double goalY;
  double maxTimePerMap;

  // d2kComponents
  terrainModel *tmodel;
  terrainGenerator *tgen;  
  collisionDetector *tcd;  // for terrain contact
  collisionDetector *cd;   // for normal use
  dynoSolver *solver;

  MAKE_COVER_FUNCTIONS(roverEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  //////////////////////////////
  // new methods for this class
  //////////////////////////////

  int simulateDriving(void);
  int resetRoverAndTerrain(terrainParams *p);

  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentCreationHook(void);
  virtual int init(configuration *cfg);
  virtual int setVariables(const ptrList *taskParams);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
};

#endif /* INCroverEval_h */
