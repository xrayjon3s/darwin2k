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

#define D2K_INTERNAL
#include <globals.h> 
#include <dyno.h>
#include <dynoGeometry.h>
#include <configuration.h>
#include <mathClasses.h>
#include <evaluator.h>
#include <evComponent.h>
#include <paramParser.h>
#include <terrain.h>
#include <collision.h>

DEFINE_CLASS_ID(terrainGenerator);

//######################################################################
//
//
//
//######################################################################
int terrainGenerator::readParams(paramParser *parser) {
  int retval = evComponent::readParams(parser);

  retval &= parser->GET_ENUM(mode);

  nx = ny = 0;
  xs = ys = 0;

  flatHeight = 0.0;
  flatLength = 4.0;
  blendDist = 1.0;
  if (mode != FROM_EVALUATOR) {
    retval &= parser->GET_INT(nx);
    retval &= parser->GET_INT(ny);
    retval &= parser->GET_DOUBLE(xs);
    retval &= parser->GET_DOUBLE(ys);
  } else {
    parser->QGET_INT(nx);
    parser->QGET_INT(ny);
    parser->QGET_DOUBLE(xs);
    parser->QGET_DOUBLE(ys);
  }

  parser->QGET_DOUBLE(flatLength);
  parser->QGET_DOUBLE(flatHeight);
  parser->QGET_DOUBLE(blendDist);

  rz = 0;
  parser->QGET_DOUBLE(rz);
  q = quaternion(cos(rz/2), 0, 0, sin(rz/2));

  origin = 0;
  parser->QGET_TRIPLE(origin);

  return retval;
}

//######################################################################
//
//
//
//######################################################################
int terrainGenerator::evInit(evaluator *Ev) {
  int retval = evComponent::evInit(Ev);

  return retval;
}

//######################################################################
//
//
//
//######################################################################
mpoly *terrainGenerator::generateFlatTerrain(double h) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n",
		xs, ys, nx, ny);
    }
    return 0;
  }

  double xsize = xs*(nx-1);
  double ysize = ys*(ny-1);
  
  mpoly *mp = new mpoly;
  mp->npts = 4;
  mp->nfaces = 1;

  mp->pts = new triple[4];
  mp->faces = new polyhedronFace[1];

  float color[3] = {0.7, 0.5, 0.1};

  mp->pts[0] = toWorld(triple(0, 0-flatLength, h));
  mp->pts[1] = toWorld(triple(xsize, 0-flatLength, h));
  mp->pts[2] = toWorld(triple(xsize, ysize, h));
  mp->pts[3] = toWorld(triple(0, ysize, h));

  mp->faces[0].indices = new int[4];
  mp->faces[0].indices[0] = 0;
  mp->faces[0].indices[1] = 1;
  mp->faces[0].indices[2] = 2;
  mp->faces[0].indices[3] = 3;
  mp->faces[0].npts = 4;
  mp->setColor(color);
  
  return mp;
}

// helper functions
inline int computeIndex(int x, int y, int nx) {
  return y*nx + x;
}

//######################################################################
//
//
//
//######################################################################
mpoly *elMapToMPoly(int nx, int ny, double xs, double ys,
		    double flatLength, triple *pts) {
  mpoly *mp = new mpoly;
  float color[3] = {0.7, 0.5, 0.1};

  if (flatLength > 0) {
    mp->npts = nx*ny+4;
    mp->nfaces = (nx-1)*(ny-1)*2 + 1;
    mp->pts = pts;
    mp->faces = new polyhedronFace[mp->nfaces];
  } else {
    mp->npts = nx*ny;
    mp->nfaces = (nx-1)*(ny-1)*2;
    mp->pts = pts;
    mp->faces = new polyhedronFace[mp->nfaces];
  }

  mp->setColor(color);
  
  int i = 0;

  for (int yi = 0; yi < ny-1; yi++) {
    for (int xi = 0; xi < nx-1; xi++) {
      polyhedronFace *f = &mp->faces[i++];
      f->npts = 3;
      f->indices = new int[3];
      f->indices[0] = computeIndex(xi, yi, nx);
      f->indices[1] = computeIndex(xi+1, yi, nx);
      f->indices[2] = computeIndex(xi, yi+1, nx);
      f = &mp->faces[i++];
      f->npts = 3;
      f->indices = new int[3];
      f->indices[0] = computeIndex(xi+1, yi, nx);
      f->indices[1] = computeIndex(xi+1, yi+1, nx);
      f->indices[2] = computeIndex(xi, yi+1, nx);
    }
  }

  if (flatLength > 0) {
    polyhedronFace *f = &mp->faces[i++];
    f->npts = 4;
    f->indices = new int[4];
    f->indices[0] = nx*ny;
    f->indices[1] = nx*ny+1;
    f->indices[2] = nx*ny+2;
    f->indices[3] = nx*ny+3;
  }

  return mp;
}
		    

//######################################################################
//
//
//
//######################################################################
mpoly *terrainGenerator::generateSinusoidalTerrain(double xWavelen, 
						   double xAmp, 
						   double xPhase,
						   double yWavelen, 
						   double yAmp, 
						   double yPhase,
						   int funcMode) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n",
		xs, ys, nx, ny);
    }
    return 0;
  }

  int nx2 = nx, ny2 = ny;
  double xs2 = xs, ys2 = ys;
  double xfreq = 1.0/xWavelen;
  double yfreq = 1.0/yWavelen;

  if (xWavelen <= 0) {
    xs2 = xs*(nx-1);
    nx2 = 2;
    xfreq = 0;
  }
  if (yWavelen <= 0) {
    ys2 = ys*(ny-1);
    ny2 = 2;
    yfreq = 0;
  }

  int npts = nx2*ny2;
  if (flatLength > 0) npts += 4;
  triple *pts = new triple[npts];

  for (int yi = 0; yi < ny2; yi++) {
    for (int xi = 0; xi < nx2; xi++) {
      double x = xi*xs2;
      double y = yi*ys2;
      double z;
      if (funcMode == 0) {
	z = sin(x*xfreq + xPhase)*xAmp + sin(y*yfreq + yPhase)*yAmp;
      } else if (funcMode == 1) {
	z = sin(x*xfreq + xPhase)*xAmp * sin(y*yfreq + yPhase)*yAmp;
      } else {
	z = sin((x+xPhase)*xfreq + (y+yPhase)*yfreq)*xAmp*yAmp;
      }
      if (y <= blendDist) {
	double ratio = y/blendDist;
	z = z*ratio + flatHeight*(1-ratio);
      }
      pts[yi*nx2 + xi] = toWorld(triple(x, y, z));
    }
  }

  if (flatLength > 0) {
    pts[nx2*ny2] = toWorld(triple(0, 0, flatHeight));
    pts[nx2*ny2+1] = toWorld(triple(0, -flatLength, flatHeight));
    pts[nx2*ny2+2] = toWorld(triple((nx2-1)*xs2, -flatLength, flatHeight));
    pts[nx2*ny2+3] = toWorld(triple((nx2-1)*xs2, 0, flatHeight));
  }

  mpoly *mp = elMapToMPoly(nx2, ny2, xs2, ys2, flatLength, pts);
  
  return mp;
}

//######################################################################
//
//
//
//######################################################################
mpoly *terrainGenerator::generateRandomTerrain(int nsamp, double exponent, 
					    double maxz) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n",
		xs, ys, nx, ny);
    }
    return NULL;
  }

  int npts = nx*ny;
  if (flatLength > 0) npts += 4;
  triple *pts = new triple[npts];

  for (int yi = 0; yi < ny; yi++) {
    for (int xi = 0; xi < nx; xi++) {
      double x = xi*xs;
      double y = yi*ys;
      double z = 0;
      for (int i = 0; i < nsamp; i++) {
	z += drand48();
      }
      z = maxz*pow((z/nsamp), exponent);
      if (y <= blendDist) {
	double ratio = y/blendDist;
	z = z*ratio + flatHeight*(1-ratio);
      }
      pts[yi*nx + xi] = toWorld(triple(x, y, z));
    }
  }
  if (flatLength > 0) {
    pts[nx*ny] = toWorld(triple(0, 0, flatHeight));
    pts[nx*ny+1] = toWorld(triple(0, -flatLength, flatHeight));
    pts[nx*ny+2] = toWorld(triple((nx-1)*xs, -flatLength, flatHeight));
    pts[nx*ny+3] = toWorld(triple((nx-1)*xs, 0, flatHeight));
  }

  mpoly *mp = elMapToMPoly(nx, ny, xs, ys, flatLength, pts);
  
  return mp;
}

//######################################################################
//
// mpoly *terrainGenerator::generateRock
//
//######################################################################
mpoly *terrainGenerator::generateRock(int isEllipsoidal,
				      const triple &dim,
				      const triple &center) {
  mpoly *mp = NULL;
  int i;
  float color[3] = {0.5, 0.4, 0.1};
  double actualZ;

  if (isEllipsoidal) {
    mp = createSphere(0.5, 100, 5, 6, color, color, actualZ);
    matrix scale(3, 3);
    scale.makeIdentity();
    scale(0, 0) = dim(0);
    scale(1, 1) = dim(1);
    scale(2, 2) = dim(2);
    quaternion Qrot(0.7071, 0.7071, 0, 0);
    scale = scale*matrix(Qrot);
    for (i = 0; i < mp->npts; i++) {
      mp->pts[i] = scale*mp->pts[i] + center;
    }
  } else {
    mp = createBlock(dim, center - dim/2, 100, color);
  }
  transformPolyCoords(mp, origin, q);

  return mp;
}

