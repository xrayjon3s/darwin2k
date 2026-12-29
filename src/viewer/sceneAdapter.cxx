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
#include <dynoGlobals.h>
#include <dynoUser.h>
#include <paramParser.h>

#include <sceneAdapter.h>

namespace viewer {

Vec3 toVec3(const triple &t) { return {t(0), t(1), t(2)}; }

Mat4 toMat4(const quaternion &q, const triple &origin) {
  // The columns are the rotated axes.
  Mat4 m = identity();
  const triple axes[3] = {triple(1, 0, 0), triple(0, 1, 0), triple(0, 0, 1)};
  tmatrix rotation = tmatrix::identity;
  rotation = q;
  for (int col = 0; col < 3; col++) {
    triple axis = rotation * axes[col];
    for (int row = 0; row < 3; row++) m[4 * col + row] = axis(row);
  }
  for (int row = 0; row < 3; row++) m[12 + row] = origin(row);
  return m;
}

Mat4 linkPose(const class link &l) {
  // x is the position of the center of mass, but the polyhedra are relative to
  // the origin of the link.
  Mat4 center = identity();
  for (int i = 0; i < 3; i++) center[12 + i] = -l.com(i);
  return toMat4(l.Q, l.x) * center;
}

static Vertex makeVertex(const triple &p, const triple &n, const float *color) {
  Vertex v;
  for (int i = 0; i < 3; i++) {
    v.position[i] = static_cast<float>(p(i));
    v.normal[i] = static_cast<float>(n(i));
    v.color[i] = color[i];
  }
  return v;
}

void addToMesh(mpoly *mp, bool smooth, Mesh *mesh) {
  if (!mp->processed) mp->process();
  for (int i = 0; i < mp->nfaces; i++) {
    const polyhedronFace &f = mp->faces[i];
    if (f.noDisplay) continue;
    auto vertex = [&](int k) {
      return makeVertex(mp->pts[f.indices[k]],
                        smooth && f.narr ? f.narr[k] : f.n, f.color);
    };
    // Faces are convex.
    for (int k = 2; k < f.npts; k++) {
      mesh->vertices.push_back(vertex(0));
      mesh->vertices.push_back(vertex(k - 1));
      mesh->vertices.push_back(vertex(k));
    }
  }
}

Mesh linkMesh(const class link &l, const SceneSettings &settings) {
  const ptrList *polys = l.mpolyList;
  if (settings.displayBPolys) {
    if (l.bpolyList) polys = l.bpolyList;
  } else if (settings.useLowDetail && l.dpolyList) {
    polys = l.dpolyList;
  }
  Mesh mesh;
  for (int i = 0; i < polys->n; i++) {
    addToMesh(static_cast<mpoly *>(polys->list[i]), settings.smoothShading,
              &mesh);
  }
  return mesh;
}

void addObstacle(cdObject *obstacle, SceneViewer *view) {
  if (!IS_OF_TYPE(obstacle, cdPolyhedronObstacle, 1)) return;
  mpoly *mp = ((cdPolyhedronObstacle *)obstacle)->p;
  if (!mp) return;
  Mesh mesh;
  addToMesh(mp, view->settings.smoothShading, &mesh);
  view->addMesh(mesh, identity);
}

static void readBool(paramParser *parser, const char *name, bool *value) {
  int number;
  if (parser->getInt(name, number, 1)) *value = number != 0;
}

static void readVec3(paramParser *parser, const char *name, Vec3 *value) {
  triple t((*value)[0], (*value)[1], (*value)[2]);
  // Sets the coordinates that are there, even if one is missing.
  parser->getTriple(name, t, 1);
  *value = toVec3(t);
}

void readSceneSettings(paramParser *parser, SceneSettings *settings) {
  SceneSettings &s = *settings;
  parser->getFloat("backgroundR", s.background[0], 1);
  parser->getFloat("backgroundG", s.background[1], 1);
  parser->getFloat("backgroundB", s.background[2], 1);
  readVec3(parser, "eyePos", &s.eyePos);
  readVec3(parser, "lookAt", &s.lookAt);
  readVec3(parser, "vup", &s.vup);
  parser->getDouble("nearClip", s.nearClip, 1);
  parser->getDouble("farClip", s.farClip, 1);
  parser->getDouble("fov", s.fov, 1);
  parser->getInt("xsize", s.xsize, 1);
  parser->getInt("ysize", s.ysize, 1);
  readBool(parser, "useLowDetail", &s.useLowDetail);
  readBool(parser, "displayBPolys", &s.displayBPolys);
  readBool(parser, "smoothShading", &s.smoothShading);
  readBool(parser, "drawWorldAxes", &s.drawWorldAxes);
  readBool(parser, "relativeToBase", &s.relativeToBase);
  readBool(parser, "displayConnectionForces", &s.displayConnectionForces);
  parser->getDouble("forceScale", s.forceScale, 1);
  parser->getDouble("momentScale", s.momentScale, 1);
}

static void printVec3(const char *name, const Vec3 &v) {
  for (int i = 0; i < 3; i++) {
    logPrintf("double %s%c = %g;\n", name, "XYZ"[i], v[i]);
  }
}

void printView(const SceneViewer &view) {
  const SceneSettings &s = view.settings;
  for (int i = 0; i < 3; i++) {
    logPrintf("float background%c = %g;\n", "RGB"[i], s.background[i]);
  }
  printVec3("eyePos", view.camera().eye());
  printVec3("lookAt", view.camera().target());
  printVec3("vup", view.camera().up());
  logPrintf("double fov = %g;\n", view.camera().fov);
  logPrintf("int xsize = %d;\n", s.xsize);
  logPrintf("int ysize = %d;\n", s.ysize);
}

}  // namespace viewer
