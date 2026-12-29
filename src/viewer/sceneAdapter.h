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

#ifndef INCsceneAdapter_h
#define INCsceneAdapter_h

#include <mesh.h>
#include <sceneViewer.h>
#include <viewMath.h>

class cdObject;
class link;
class mpoly;
class paramParser;
class ptrList;
class quaternion;
class triple;

// Conversions from the simulator's classes to those of the viewer. Everything
// that depends on ptrList and the matrix classes should go here.
namespace viewer {

Vec3 toVec3(const triple &t);

/// transformation for a body with the given orientation and origin
Mat4 toMat4(const quaternion &q, const triple &origin);

/// transformation from the coordinates of a link's polyhedra to the world
Mat4 linkPose(const class link &l);

/** Adds the faces of a polyhedron to a mesh. smooth: use the normals of the
 * vertices, if there are any, instead of those of the faces.
 */
void addToMesh(mpoly *mp, bool smooth, Mesh *mesh);

/** The mesh for a link: the polyhedra for collision detection or display if
 * they are requested and exist, or else those for the inertia
 */
Mesh linkMesh(const class link &l, const SceneSettings &settings);

/// adds a collision detection obstacle to the scene if it is a polyhedron
void addObstacle(cdObject *obstacle, SceneViewer *view);

/// reads the variables that the parameter files have for the displays
void readSceneSettings(paramParser *parser, SceneSettings *settings);

/// prints the current view in the format of the parameter files
void printView(const SceneViewer &view);

}  // namespace viewer

#endif /* INCsceneAdapter_h */
