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
//   $Id: terrainGenerator.cxx,v 1.12 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: terrainGenerator.cxx,v $
//   Revision 1.12  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <ddRandom.h>
#include <dyno.h>
#include <dynoGeometry.h>
#include <configuration.h>
#include <mathClasses.h>
#include <d2kSimulator.h>
#include <d2kComponent.h>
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
  int retval = d2kComponent::readParams(parser);

  retval &= parser->getEnum(
      "mode", {"FROM_EVALUATOR", "FLAT", "SINUSOID", "RANDOM"}, mode);

  nx = ny = 0;
  xs = ys = 0;

  flatHeight = 0.0;
  flatLength = 4.0;
  blendDist = 1.0;
  if (mode != FROM_EVALUATOR) {
    retval &= parser->GET_INT(nx);
    retval &= parser->GET_INT(ny);
    retval &= parser->GET_QUANTITY(xs, "m");
    retval &= parser->GET_QUANTITY(ys, "m");
  } else {
    parser->QGET_INT(nx);
    parser->QGET_INT(ny);
    parser->QGET_QUANTITY(xs, "m");
    parser->QGET_QUANTITY(ys, "m");
  }

  parser->QGET_QUANTITY(flatLength, "m");
  parser->QGET_QUANTITY(flatHeight, "m");
  parser->QGET_QUANTITY(blendDist, "m");

  rz = 0;
  parser->QGET_QUANTITY(rz, "rad");
  q = quaternion(cos(rz / 2), 0, 0, sin(rz / 2));

  origin = 0;
  parser->QGET_QUANTITY(origin, "m");

  return retval;
}

//######################################################################
//
//
//
//######################################################################
int terrainGenerator::simInit(d2kSimulator *Ev) {
  int retval = d2kComponent::simInit(Ev);

  return retval;
}

//######################################################################
//
//
//
//######################################################################
std::unique_ptr<mpoly> terrainGenerator::generateFlatTerrain(double h) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n", xs, ys,
                nx, ny);
    }
    return 0;
  }

  double xsize = xs * (nx - 1);
  double ysize = ys * (ny - 1);

  auto mp = std::make_unique<mpoly>();
  mp->pts.resize(4);
  mp->faces.resize(1);

  float color[3] = {0.7, 0.5, 0.1};

  mp->pts[0] = toWorld(triple(0, 0 - flatLength, h));
  mp->pts[1] = toWorld(triple(xsize, 0 - flatLength, h));
  mp->pts[2] = toWorld(triple(xsize, ysize, h));
  mp->pts[3] = toWorld(triple(0, ysize, h));

  mp->faces[0].indices = {0, 1, 2, 3};
  mp->setColor(color);

  return mp;
}

// helper functions
inline int computeIndex(int x, int y, int nx) { return y * nx + x; }

//######################################################################
//
//
//
//######################################################################
std::unique_ptr<mpoly> elMapToMPoly(int nx, int ny, double xs, double ys,
                                    double flatLength,
                                    std::vector<triple> pts) {
  auto mp = std::make_unique<mpoly>();
  float color[3] = {0.7, 0.5, 0.1};

  mp->pts = std::move(pts);
  mp->faces.resize((nx - 1) * (ny - 1) * 2 + (flatLength > 0 ? 1 : 0));

  mp->setColor(color);

  int i = 0;

  for (int yi = 0; yi < ny - 1; yi++) {
    for (int xi = 0; xi < nx - 1; xi++) {
      polyhedronFace *f = &mp->faces[i++];
      f->indices = {computeIndex(xi, yi, nx), computeIndex(xi + 1, yi, nx),
                    computeIndex(xi, yi + 1, nx)};
      f = &mp->faces[i++];
      f->indices = {computeIndex(xi + 1, yi, nx),
                    computeIndex(xi + 1, yi + 1, nx),
                    computeIndex(xi, yi + 1, nx)};
    }
  }

  if (flatLength > 0) {
    polyhedronFace *f = &mp->faces[i++];
    f->indices = {nx * ny, nx * ny + 1, nx * ny + 2, nx * ny + 3};
  }

  return mp;
}

//######################################################################
//
//
//
//######################################################################
std::unique_ptr<mpoly> terrainGenerator::generateSinusoidalTerrain(
    double xWavelen, double xAmp, double xPhase, double yWavelen, double yAmp,
    double yPhase, int funcMode) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n", xs, ys,
                nx, ny);
    }
    return 0;
  }

  int nx2 = nx, ny2 = ny;
  double xs2 = xs, ys2 = ys;
  double xfreq = 1.0 / xWavelen;
  double yfreq = 1.0 / yWavelen;

  if (xWavelen <= 0) {
    xs2 = xs * (nx - 1);
    nx2 = 2;
    xfreq = 0;
  }
  if (yWavelen <= 0) {
    ys2 = ys * (ny - 1);
    ny2 = 2;
    yfreq = 0;
  }

  int npts = nx2 * ny2;
  if (flatLength > 0) npts += 4;
  std::vector<triple> pts(npts);

  for (int yi = 0; yi < ny2; yi++) {
    for (int xi = 0; xi < nx2; xi++) {
      double x = xi * xs2;
      double y = yi * ys2;
      double z;
      if (funcMode == 0) {
        z = sin(x * xfreq + xPhase) * xAmp + sin(y * yfreq + yPhase) * yAmp;
      } else if (funcMode == 1) {
        z = sin(x * xfreq + xPhase) * xAmp * sin(y * yfreq + yPhase) * yAmp;
      } else {
        z = sin((x + xPhase) * xfreq + (y + yPhase) * yfreq) * xAmp * yAmp;
      }
      if (y <= blendDist) {
        double ratio = y / blendDist;
        z = z * ratio + flatHeight * (1 - ratio);
      }
      pts[yi * nx2 + xi] = toWorld(triple(x, y, z));
    }
  }

  if (flatLength > 0) {
    pts[nx2 * ny2] = toWorld(triple(0, 0, flatHeight));
    pts[nx2 * ny2 + 1] = toWorld(triple(0, -flatLength, flatHeight));
    pts[nx2 * ny2 + 2] =
        toWorld(triple((nx2 - 1) * xs2, -flatLength, flatHeight));
    pts[nx2 * ny2 + 3] = toWorld(triple((nx2 - 1) * xs2, 0, flatHeight));
  }

  auto mp = elMapToMPoly(nx2, ny2, xs2, ys2, flatLength, std::move(pts));

  return mp;
}

//######################################################################
//
//
//
//######################################################################
std::unique_ptr<mpoly> terrainGenerator::generateRandomTerrain(int nsamp,
                                                               double exponent,
                                                               double maxz) {
  if (xs <= 0 || ys <= 0 || nx <= 0 || ny <= 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainGenerator::generateFlatTerrain");
      logPrintf("  bad parameters xs = %g ys = %g nx = %d ny = %d\n", xs, ys,
                nx, ny);
    }
    return NULL;
  }

  int npts = nx * ny;
  if (flatLength > 0) npts += 4;
  std::vector<triple> pts(npts);

  for (int yi = 0; yi < ny; yi++) {
    for (int xi = 0; xi < nx; xi++) {
      double x = xi * xs;
      double y = yi * ys;
      double z = 0;
      for (int i = 0; i < nsamp; i++) {
        z += randomDouble();
      }
      z = maxz * pow((z / nsamp), exponent);
      if (y <= blendDist) {
        double ratio = y / blendDist;
        z = z * ratio + flatHeight * (1 - ratio);
      }
      pts[yi * nx + xi] = toWorld(triple(x, y, z));
    }
  }
  if (flatLength > 0) {
    pts[nx * ny] = toWorld(triple(0, 0, flatHeight));
    pts[nx * ny + 1] = toWorld(triple(0, -flatLength, flatHeight));
    pts[nx * ny + 2] = toWorld(triple((nx - 1) * xs, -flatLength, flatHeight));
    pts[nx * ny + 3] = toWorld(triple((nx - 1) * xs, 0, flatHeight));
  }

  auto mp = elMapToMPoly(nx, ny, xs, ys, flatLength, std::move(pts));

  return mp;
}

//######################################################################
//
// mpoly *terrainGenerator::generateRock
//
//######################################################################
std::unique_ptr<mpoly> terrainGenerator::generateRock(int isEllipsoidal,
                                                      const triple &dim,
                                                      const triple &center,
                                                      int detailLevel,
                                                      int randomOrientation) {
  std::unique_ptr<mpoly> mp;
  int i;
  float color[3] = {0.5, 0.4, 0.1};
  double actualZ;
  int nbands, nfacets;

  if (isEllipsoidal) {
    if (detailLevel == 0) {
      nbands = 3;
      nfacets = 6;
    } else if (detailLevel <= 1) {
      nbands = 4;
      nfacets = 6;
    } else {
      nbands = 6;
      nfacets = 8;
    }
    mp = createSphere(0.5, 100, 6, 8, color, color, actualZ);
    matrix scale(3, 3);
    scale.makeIdentity();
    scale(0, 0) = dim(0);
    scale(1, 1) = dim(1);
    scale(2, 2) = dim(2);
    quaternion Qrot(0.7071, 0.7071, 0, 0);
    scale = scale * matrix(Qrot);

    if (randomOrientation) {
      quaternion Qrot2(randomDouble(), randomDouble(), randomDouble(),
                       randomDouble());
      Qrot2.normalize();
      scale = matrix(Qrot2) * scale;
    }

    for (i = 0; i < isize(mp->pts); i++) {
      mp->pts[i] = scale * mp->pts[i] + center;
    }
  } else {
    mp = createBlock(dim, center - dim / 2, 100, color);
  }
  transformPolyCoords(*mp, origin, q);

  return mp;
}

std::vector<std::unique_ptr<mpoly>>
terrainGenerator::createRocksFromDistribution(double coverage, double a2,
                                              double d2, double dmin,
                                              double dmax, long seed) {
  double N0;
  double k1, k2;
  double A = coverage * (xs * ys);
  double areaCovered = 0;

  double d1 = 0;
  double a1 = coverage;

  k2 = (log(a1) - log(a2)) / (d2 - d1);
  k1 = a1 * exp(k2 * d1);

  if (seed > 0) {
    logPrintf("terrainGenerating: setting seed to %d\n", seed);
    seedRandom(seed);
  }

  // compute N0, the expected areal density of rocks w/ diameter dmin
  N0 = k1 * k2 * exp(-k2 * dmin);

  std::vector<std::unique_ptr<mpoly>> rocks;

  while (areaCovered < A) {
    // compute a candidate diameter
    double d = randomDouble() * (dmax - dmin) + dmin;

    double k = randomDouble() * N0;

    // compute the probability of generating a rock of diameter d
    double pd = k1 * k2 * exp(-k2 * d);
    if (k <= pd) {
      double xsize = d * (randomDouble() * 0.5 + 0.75);
      double ysize = d * (randomDouble() * 0.5 + 0.75);
      double zsize = d * (randomDouble() * 0.5 + 0.75);

      double minDim = xsize;
      if (ysize < minDim) minDim = ysize;
      if (zsize < minDim) minDim = zsize;

      double xc = randomDouble() * xs;
      double yc = randomDouble() * ys;
      double zc = randomDouble() * (minDim / 4) + minDim / 4;

      int detailLevel = 2;
      if (minDim <= 1.5) detailLevel = 1;
      if (minDim <= 0.75) detailLevel = 0;

      auto mp = generateRock(1, triple(xsize, ysize, zsize), triple(xc, yc, zc),
                             detailLevel, 1);

      areaCovered += M_PI * d * d / 4;
      rocks.push_back(std::move(mp));
    }
  }

  return rocks;
}

std::vector<std::unique_ptr<mpoly>>
terrainGenerator::createRocksFromDistribution(rockDistribution dist,
                                              double dmin, double dmax,
                                              long seed) {
  switch (dist) {
    case COVERAGE_10:
      return createRocksFromDistribution(0.1, 0.01, 0.688, dmin, dmax, seed);
    case COVERAGE_20:
      return createRocksFromDistribution(0.2, 0.01, 1.13, dmin, dmax, seed);
    case COVERAGE_30:
      return createRocksFromDistribution(0.3, 0.01, 1.313, dmin, dmax, seed);
    case COVERAGE_40:
      return createRocksFromDistribution(0.4, 0.1, 0.625, dmin, dmax, seed);
    default:
      break;
  }
  logError("terrainGenerator::createRocksFromDistribution");
  logPrintf("  bad distribution type %d\n", dist);
  return {};
}
