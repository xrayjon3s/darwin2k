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
// CVS ID:
//   $Id: dynoGeometry.h,v 1.24 2003/02/12 01:46:42 xrayjones Exp $
//
// Change history:
//   $Log: dynoGeometry.h,v $
//   Revision 1.24  2003/02/12 01:46:42  xrayjones
//   Added dependent include files
//
//   Revision 1.23  2002/02/12 17:22:53  xrayjones
//   Dyno demos
//
//   Revision 1.22  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCdynoGeometry_h
#define INCdynoGeometry_h

#ifdef D2K_INTERNAL
#include <dyno.h>
#else
#include <darwin2k/dyno.h>
#endif

#define ELBOW_BASE "elbowBase"
#define ELBOW_TIP "elbowTip"

class mpoly;
class part;
class assembly;
class triple;

const double geomMinDim = 0.001;
const double geomCollGap = 0.001;
extern thread_local int lowDetailTubeNumSides;

/** @name dynoGeometry.h
 * @memo Convenience functions for creating link geometry.
 * @doc dynoGeometry.h provides a number of functions for creating mpolys,
 * parts, and assemblies.
 */
//@{

extern int dynoGeometry_h;

/** computes the inner radius for an n-gon with the given outer radius
 * and wall thickness.  */
double computeInnerRadius(int n, double outerRadius, double t);

/** computes the outer radius for an n-gon with the given inner radius
 * and wall thickness.  */
double computeOuterRadius(int n, double innerRadius, double t);

/** computes a multiplier to adjust the density of a regular, n-sided polygon
 * so that its mass will be the same as a disc of the same radius */
double adjustDensity(int nsides);

/// transforms the coordinates of p's mpolys and connectors by trans and q
void transformPartCoords(part *p, const triple &trans, const quaternion &q);

/// transforms the coordinates of p by trans and q
void transformPolyCoords(mpoly &p, const triple &trans, const quaternion &q);

/// transforms the coordinates of the mpolys in p by trans and q
void transformPolyListCoords(std::vector<std::unique_ptr<mpoly>> &p,
                             const triple &trans, const quaternion &q);

/** creates an mpoly for a solid block.  dim specifies the size of the
 * block in the x, y, and z directions.  One corner of the block
 * is at the location given by offset; the other is at (offset+dim). */
std::unique_ptr<mpoly> createBlock(const triple &dim, const triple &offset,
                                   double density, const float *color);

/** creates a list of mpolys representing a regular, hollow prism.
 * n is the number of sides, l is the length, r is the radius (measured
 * from the center to the vertices on the outside surface of the prism),
 * and t is the wall thickness.  density and color provide the obvious
 * things.  if computeNormals is 1 then per-vertex normals will be computed.
 */
std::vector<std::unique_ptr<mpoly>> makeRegularHollowPrism(
    int n, double l, double r, double t, double density, const float *color,
    int computeNormals = 0);
/** creates an mpolys representing a regular prism.
 * n is the number of sides, l is the length, and r is the radius (measured
 * from the center to the vertices on the outside surface of the prism).
 * Density and color provide the obvious things.  if computeNormals is
 * 1 then per-vertex normals will be computed.
 */
std::unique_ptr<mpoly> makeRegularPrism(int n, double l, double r,
                                        double density, const float *color,
                                        int computeNormals = 0,
                                        int includeEnds = 1);

/// deprecated; see src/dyno/dynoAux/geometry.cxx for details
std::unique_ptr<part> makeElbowHalf(double w, double h, double l,
                                    double density, const float *color);
/** creates a part consisting of a single block.  One corner of the block
 * is at (0, 0, 0) and the other is at (dim). */
std::unique_ptr<part> createBlockPart(const triple &dim, double density,
                                      const float *color);

/** makes a simple joint consisting of two identical pieces connected by
 * a revolute joint.  */
std::unique_ptr<assembly> makeElbowJoint(synObject *owner, double w, double h,
                                         double l, double density,
                                         const float *color1,
                                         const float *color2);
/** makes a part for a box beam.  <ul>
 * <li> len - lenght
 * <li> iw - inner width
 * <li> ow - outer width
 * <li> ih - inner height
 * <li> oh - outer height
 * <li> density - material density for the beam
 * <li> addBounding - if non-zero, a bounding mpoly will be added to the part
 * <li> color - if non-NULL, the RGB color for the part.
 * </ul>
 */
std::unique_ptr<part> makeBoxBeam(double len, double iw, double ow, double ih,
                                  double oh, double density, int addBounding,
                                  const float *color);

/// makes a two-piece, box-section telescoping beam
std::unique_ptr<assembly> makeTelescopingBeam(
    synObject *owner, double l1, double l2, double ow, double wt, double oh,
    double ht, double density, const float *color1, const float *color2);

/// makes a three-piece, box-section telescoping beam
std::unique_ptr<assembly> makeTelescopingBeam3(
    synObject *owner, double l1, double l2, double l3, double ow, double wt,
    double oh, double ht, double density, const float *color1,
    const float *color2, const float *color3);

/// makes a U-bracket (yoke)
std::vector<std::unique_ptr<mpoly>> makeUbracket(double radius, double width,
                                                 double clearance,
                                                 double thickness,
                                                 double density,
                                                 const float *color);

/** makes a 3-segment telescoping tube. */
std::unique_ptr<assembly> makeTelescopingTube(
    synObject *owner, double l1, double l2, double l3, double outerRad,
    double t, int nsides, int lowDetailNSides, double density,
    const float *color1, const float *color2, const float *color3);
/** creates a disc.  The flat faces of the disc are parallel to the x-y
 * plane.  The lower disc is centered at (0, 0, 0), and has a connector
 * there; the upper disc is centered at (0, 0, thickness).  if
 * includeBounding is non-zero, then a bounding mpoly consisting of
 * only the edges (not the two flat faces) is added. */
std::unique_ptr<part> createDiscPart(double radius, double thickness,
                                     double density, int numFacets,
                                     const float *color1, const float *color2,
                                     int includeBounding = 0);

/** computes the actual Z extent of a polygonal approximation of a sphere,
 * as created by createSphere() */
double computeSphereActualZ(double radius, int numRings, int numFacets);

/** creates a polygonal approximation of a sphere.  The sphere is
 * composed of a numRings rings of polygons about the Z axis, with
 * numFacets polygons in each ring.  The top and bottom of the sphere
 * are capped by polygons (that is, the facets of the top and bottom rings
 * do not meet at a point); thus, the actual z extent of the sphere is
 * slightly less than the radius; the z extent is returned in actualZ.
 * (The difference between actualZ and the radius is 0.5*radius/numRings-1).
 * color1 is used for for the top and bottom rings; for other rings, color1
 * and color2 alternate with each facet. */
std::unique_ptr<mpoly> createSphere(double radius, double density, int numRings,
                                    int numFacets, const float *color1,
                                    const float *color2, double &actualZ);
/// creates a sphere.  The sphere has one connector at (0, 0, radius)
std::unique_ptr<part> createSpherePart(double radius, double density,
                                       int numRings, int numFacets,
                                       double &actualZ, const float *color1,
                                       const float *color2);
/** extrudes a polygon to form a solid.
 * Assumes that v points in the direction opposite the normal computed
 * with the right hand rule, and copies pts[] rather than using it
 * directly (i.e. caller should free pts[] if necessary after calling
 * this function)
 */
std::unique_ptr<mpoly> extrudePolygon(int n, triple *pts, const triple &v,
                                      double density, const float *color,
                                      int computeNormals);

/** makes an mpoly composed of a block attached to a half-cylinder, so that
 * the half-cylinder's rounded surface is tangent to two opposite sides of
 * the block.
 */
std::unique_ptr<mpoly> makeRoundedRectangle(double r, double d, double t,
                                            double density, const float *color);

/** connects two assemblies.  This function connects a1 and a2 using
 * the connectors cnId1 and cnId2.  twistDegrees specifies a rotation
 * angle about the connection axis. */
int connectAssemblies(assembly *a1, int cnId1, std::unique_ptr<assembly> a2,
                      int cnId2, double twistDegrees = 0, int useJoint = 0);

/** @name Global color definitions
<pre>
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
const float G_RED1[3] = {1, 0.2, 0.2};
const float G_RED2[3] = {1, 0.4, 0.4};
const float G_DARKGREY[3] = {0.1, 0.1, 0.1};
</pre>

gcolorTab contains all of the colors defined above, and numGColors
is the number of entries in gcolorTab.
<pre>
extern const float *gcolorTab[];
const int numGColors = 17;
</pre>
*/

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
const float G_RED1[3] = {1, 0.2, 0.2};
const float G_RED2[3] = {1, 0.4, 0.4};
const float G_DARKGREY[3] = {0.1, 0.1, 0.1};

extern const float *gcolorTab[];

const int numGColors = 17;

/** reads an mpoly from the indicated file pointer.
 * The format for the file is:
 * <ul>
 * <li>1 float for density; units assumed kg/m^3
 * <li>3 floats for R, G, B, each from 0 to 1
 * <li>1 int for number of vertices
 * <li>list of vertices, with x, y, and z for each vertex
 * <li>1 int for the number of faces <em>nfaces</em>
 * <li>a list of <em>nfaces</em> polyhedron faces. For each face:
 *   <ul>
 *   <li>1 int for the number of points in the face <em>npts</em>
 *   <li>a list of <em>npts</em> ints specifying the indices of the points
 *       in the list of vertices.  The points should be in
 *       counter-clockwise order, when viewed from outside the polyhedron.
 *   </ul>
 * </ul>
 * <p>
 * A file describing a red cube with density 1000 kg/m^2, with 1m edges
 * and centered at (0.5, 0.5, 0.5) would look like this:
 * <pre>
  1000
  1.0 0.0 0.0

  8

  0 0 0
  1 0 0
  1 1 0
  0 1 0
  0 0 1
  1 0 1
  1 1 1
  0 1 1

  6

  4
  3 2 1 0

  4
  4 5 6 7

  4
  0 1 5 4

  4
  2 3 7 6

  4
  1 2 6 5

  4
  0 4 7 3
  </pre>
  *
  */
std::unique_ptr<mpoly> readMPoly(FILE *fp, int process = 1);
//@}

/** reads a list of mpoly from the indicated file pointer.
 * The first string in the file should be the number of mpolys to be read;
 * the rest of the file should describe the specified number of mpolys,
 * in the format used by readMPoly().
 * A vector of pointers to mpolys is returned; the caller is responsible for
 * freeing both the mpolys and the vector.
 * @return a vector on success, NULL on error
 * @see readMPoly
 */
std::unique_ptr<std::vector<std::unique_ptr<mpoly>>> readMPolyList(
    FILE *fp, int process = 1);

#endif /* INCdynoGeometry_h */
