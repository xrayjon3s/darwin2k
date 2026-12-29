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

#ifndef INCsynViewerDisplay_h
#define INCsynViewerDisplay_h

#include <map>
#include <memory>
#include <vector>

#include <synDisp.h>

#include <sceneViewer.h>

class path;
class payload;

/// Display for simulations that uses viewer::SceneViewer
class synViewerDisplay : public synDisplay {
 public:
  std::unique_ptr<viewer::SceneViewer> view;

  MAKE_COVER_FUNCTIONS_NO_CONS(synViewerDisplay);
  DECLARE_PARENT_CLASS(synDisplay);

  /// parser may be NULL. Throws std::runtime_error without a graphical display.
  synViewerDisplay(d2kSimulator *sim, const char *name, paramParser *parser);

  virtual void addCfg(configuration *cfg,
                      enum axesDisplayType showAxes = synDisplay::NONE);
  virtual void removeCfg(configuration *cfg);
  void addPayload(payload *p);
  void addPath(path *p);

  virtual void print(const char *) {}
  virtual void drawScene(void);

  /** Shows the state of the simulation. Returns when the simulation should go
   * on; _paused says whether to wait for the user.
   */
  virtual void updateDisplay(void);
  virtual void mainLoop(void);
  virtual int paused(void);
  virtual void showConnectors(enum axesDisplayType) {}
  virtual int setSize(int xsize, int ysize);
  virtual void resetViewpoint(void);
  virtual void renderFramesToFiles(const char *baseName, int startingFrame = 0);
  virtual void stopFileRendering(void);
  virtual int saveFrame(const char *filename, int saveRange = 0);
  virtual void saveViewpoint(void) {}
  virtual int restoreViewpoint(void) { return 1; }
  virtual void printViewpoint(FILE *fp);
  virtual void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void);

 private:
  void addPanelSections(void);
  void addForceLines(viewer::LineSet *lines);
  void drawConfigurations(void);
  void drawMetrics(void);

  struct CfgInfo {
    int id;
    int links, joints, dofs;
    double mass;
  };
  std::map<configuration *, CfgInfo> cfgInfo;
  std::map<configuration *, std::vector<int>> cfgMeshes;
};

#endif /* INCsynViewerDisplay_h */
