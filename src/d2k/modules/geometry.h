#ifndef INCgeometry_h
#define INCgeometry_h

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
			const float *color, int computeNormals = 0);
part *makeElbowHalf(double w, double h, double l, double density, 
		    const float *color);
part *createBlockPart(const triple &dim, double density, const float *color);
assembly *makeElbowJoint(module *m, double w, double h, double l,
			 double density, const float *color1,
			 const float *color2);
part *makeBoxBeam(double len, double iw, double ow, double ih, double oh,
		  double density, int addLowDetail, const float *color);
assembly *makeTelescopingBeam(module *mod, 
			      double l1, double l2,
			      double ow, double wt, 
			      double oh, double ht,
			      double density,
			      const float *color1,
			      const float *color2);
assembly *makeTelescopingBeam3(module *mod, 
			       double l1, double l2, double l3,
			       double ow, double wt,
			       double oh, double ht,
			       double density,
			       const float *color1,
			       const float *color2,
			       const float *color3);
assembly *makeTelescopingTube(module *mod, 
			      double l1, double l2, double l3,
			      double or, double t, 
			      int nsides,
			      int lowDetailNSides,
			      double density,
			      const float *color1,
			      const float *color2,
			      const float *color3);
part *createDiscPart(double radius, double thickness, double density,
		     int numFacets, const float *color,
		     int includeLowDetail = 0);
mpoly *extrudePolygon(int n, triple *pts, const triple &v,
		      double density, const float *color,
		      int computeNormals);
mpoly *makeRoundedRectangle(double r, double d, double t,
			    double density, const float *color);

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

#endif /* INCgeometry_h */
