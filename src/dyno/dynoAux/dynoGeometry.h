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

#ifndef INCdynoGeometry_h
#define INCdynoGeometry_h

#define ELBOW_BASE "elbowBase"
#define ELBOW_TIP "elbowTip"

class mpoly;
class part;
class assembly;
class triple;

const double geomMinDim = 0.001;
const double geomCollGap = 0.001;
extern int lowDetailTubeNumSides;

double adjustDensity(int nsides);
double computeInnerRadius(int n, double outerRadius, double t);
double computeOuterRadius(int n, double innerRadius, double t);

void transformPartCoords(part *p, const triple &trans, const quaternion &q);
void transformPolyCoords(mpoly *p, const triple &trans, const quaternion &q);
void transformPolyListCoords(ptrList *p, const triple &trans, 
			     const quaternion &q);
mpoly *createBlock(const triple &dim, const triple &offset,
		   double density, const float *color);
mpoly *makePrismFromPoints(triple *pts, double density, const float *color);
ptrList *makeRegularHollowPrism(int n, double l, double r, double t,
				double density, const float *color,
				int computeNormals = 0);
mpoly *makeRegularPrism(int n, double l, double r, double density,
			const float *color, int computeNormals = 0,
			int includeEnds = 1);
part *makeElbowHalf(double w, double h, double l, double density, 
		    const float *color);
part *createBlockPart(const triple &dim, double density, const float *color);
assembly *makeElbowJoint(synObject *owner, double w, double h, double l,
			 double density, const float *color1,
			 const float *color2);
part *makeBoxBeam(double len, double iw, double ow, double ih, double oh,
		  double density, int addBounding, 
		  const float *color);
assembly *makeTelescopingBeam(synObject *owner, 
			      double l1, double l2,
			      double ow, double wt, 
			      double oh, double ht,
			      double density,
			      const float *color1,
			      const float *color2);
assembly *makeTelescopingBeam3(synObject *owner, 
			       double l1, double l2, double l3,
			       double ow, double wt,
			       double oh, double ht,
			       double density,
			       const float *color1,
			       const float *color2,
			       const float *color3);
assembly *makeTelescopingTube(synObject *owner, 
			      double l1, double l2, double l3,
			      double outerRad, double t, 
			      int nsides,
			      int lowDetailNSides,
			      double density,
			      const float *color1,
			      const float *color2,
			      const float *color3);
part *createDiscPart(double radius, double thickness, double density,
		     int numFacets, const float *color,
		     int includeLowDetail = 0);
part *createSpherePart(double radius, double density,
		       int numRings, int numFacets, const float *color);
mpoly *extrudePolygon(int n, triple *pts, const triple &v,
		      double density, const float *color,
		      int computeNormals);
mpoly *makeRoundedRectangle(double r, double d, double t,
			    double density, const float *color);
mpoly *readMPoly(FILE *fp);

int connectAssemblies(assembly *a1, int cnId1,
		      assembly *a2, int cnId2,
		      double twistDegrees = 0);

const float G_WHITE[3] = {1, 1, 1};
const float G_BLACK[3] = {0, 0, 0};
const float G_GREY1[3] = {0.4, 0.4, 0.4};
const float G_GREY2[3] = {0.7, 0.7, 0.7};
const float G_BLUE1[3] = {0.2, 0.2, 0.6};
const float G_BLUE2[3] = {0.5, 0.5, 0.9};
const float G_GREEN1[3] = {0.1, 0.6, 0};
const float G_GREEN2[3] = {0.2, 1, 0};
const float G_YELLOW1[3] = {0.6, 0.6, 0.1};
const float G_YELLOW2[3] = {1, 1, 0.2};
const float G_PURPLE1[3] = {0.5, 0.1, 0.7};
const float G_PURPLE2[3] = {0.7, 0.2, 0.9};
const float G_ORANGE1[3] = {1.0, 0.35, 0.0};
const float G_ORANGE2[3] = {1, 0.63, 0.2};

extern const float *gcolorTab[];

const int numGColors = 14;

#endif /* INCdynoGeometry_h */
