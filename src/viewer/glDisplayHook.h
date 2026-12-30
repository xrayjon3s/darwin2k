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

#ifndef INCglDisplayHook_h
#define INCglDisplayHook_h

#include <string>

#include <d2kDisplayHook.h>

class synViewerDisplay;

/** The display component of simulations. It has the name that the parameter
 * files use, which comes from the original OpenGL display.
 */
class glDisplayHook : public d2kDisplayHook {
 public:
  MAKE_COVER_FUNCTIONS(glDisplayHook);
  DECLARE_PARENT_CLASS(d2kDisplayHook);

  virtual int readParams(paramParser *p);

  /// opens the window, or a new one if there is one
  virtual int init(std::vector<configuration *> *Cfgs);

  /// sets violated to 1 if the user wants to quit
  virtual int update(int &violated);
  virtual void setPauseState(int paused);
  virtual int getPauseState(void);
  virtual int cleanup(void);

 private:
  int recordFrames = 0;
  int startingFrame = 0;
  std::string animBaseName = "evalAnim";
  synViewerDisplay *display = nullptr;
};

#endif /* INCglDisplayHook_h */
