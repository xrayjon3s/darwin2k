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

#ifndef INCterrain_h
#define INCterrain_h

class contactConstraint;
class collisionDetector;
class contactPatch;
class cdPolyhedronObstacle;
class module;
class footModule;
class wheelModule;
class dynoContactor;

#ifdef D2K_INTERNAL
#include <dynoCollision.h>
#else
#include <darwin2k/dynoCollision.h>
#endif

//////////////////////////////////////////////////////////////////////
// terrainModel - virtual base class for models of terrain
//   interactions: looks for a collisionDetector with label
//                 "intersector" in evaluator's evComponents
//////////////////////////////////////////////////////////////////////
class terrainModel : public evComponent {
public:
  dynoContactor *dc;
  double tol;
  int checkViolations;
  int useEndPoints;
  char terrainFilename[200];
  ptrList terrainRecs;

  MAKE_COVER_FUNCTIONS(terrainModel);
  DECLARE_PARENT_CLASS(evComponent);

  ////////////////////////////////////////
  // other interaction should be done 
  // through evComponent::update()
  ////////////////////////////////////////
  virtual int evInit(evaluator *ev);
  virtual int init(configuration *Cfg);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  cdPolyhedronObstacle *getTerrainObj(int i) {
    return getTerrainRec(i)->o;
  }
  
  cdRecord *getTerrainRec(int i) {
    return (cdRecord *)terrainRecs(i);
  }
};


//////////////////////////////////////////////////////////////////////
//
// terrainGenerator stuff
//
//////////////////////////////////////////////////////////////////////
class terrainGenerator : public evComponent {
public:
  MAKE_COVER_FUNCTIONS(terrainGenerator);
  DECLARE_PARENT_CLASS(evComponent);

  enum terrainMode { FROM_EVALUATOR = 0, FLAT, SINUSOID, RANDOM };

  collisionDetector *cd;
  terrainModel *tm;
  cdPolyhedronObstacle *o;

  int mode;
  int nx, ny;       // # cells in x, y direction
  triple origin;    // map origin
  double xs, ys;    // x, y cellsize
  double rz;        // orientation (rotation about z)
  quaternion q;
  double flatLength;   
  double flatHeight;
  double blendDist;
  
  //////////////////////////////	
  // new methods
  //////////////////////////////
  terrainGenerator(void) { cd = 0; tm = 0; o = 0; }

  int generateFlatTerrain(double h);
  int generateSinusoidalTerrain(double xWavelen, double xAmp, double xPhase,
				double yWavelen, double yAmp, double yPhase,
				int funcMode);
  int generateRandomTerrain(int nsamp, double exponent, double max);

  int deleteObstacle(void);

  triple toWorld(const triple &xmap) {
    return q*xmap*(~q) + origin;
  }
  
  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(paramParser *parser);

  virtual int setVariables(const ptrList *taskParamRecs) { return 1; }
  virtual int evInit(evaluator *Ev);
};

#endif /* INCterrain_h */

