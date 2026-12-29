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

#ifndef INCdynoViewerDisplay_h
#define INCdynoViewerDisplay_h

#include <map>
#include <memory>
#include <vector>

#include <dynoDisp.h>

#include <sceneViewer.h>

/// Display for programs that only use the dynamics library
class dynoViewerDisplay : public dynoDisplay {
 public:
  std::unique_ptr<viewer::SceneViewer> view;

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoViewerDisplay);
  DECLARE_PARENT_CLASS(dynoDisplay);

  /// parser may be NULL. Throws std::runtime_error without a graphical display.
  dynoViewerDisplay(dynamicSystem *ds, paramParser *parser);

  virtual void addMechanism(mechanism *mech,
                            enum axesDisplayType showAxes = dynoDisplay::NONE);
  virtual void removeMech(mechanism *mech);
  virtual void print(const char *) {}
  virtual void drawScene(void);

  /** Shows the state of the simulation. Returns 0 when the simulation should
   * go on, and 1 to quit; _paused says whether to wait for the user.
   */
  virtual int updateDisplay(void);
  virtual int paused(void);
  virtual void showConnectors(enum axesDisplayType) {}
  virtual int setSize(int xsize, int ysize);
  virtual void renderFramesToFiles(const char *baseName);
  virtual void stopFileRendering(void);
  virtual int saveFrame(const char *filename, int saveRange = 0);
  virtual void saveViewpoint(void) {}
  virtual int restoreViewpoint(void) { return 1; }
  virtual void printViewpoint(FILE *fp);
  virtual void viewAll(void);

 private:
  void drawMechanisms(void);

  dynamicSystem *ds;
  std::map<mechanism *, std::vector<int>> meshes;
};

#endif /* INCdynoViewerDisplay_h */
