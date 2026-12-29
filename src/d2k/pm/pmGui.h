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

#ifndef INCpmGui_h
#define INCpmGui_h

#include <memory>

class pmObject;

/** Interface between the population manager and its display. The program
 * provides one implementation of createPmGui(): pmNoGui.cxx for no display,
 * or one of the graphical ones.
 */
class pmGui {
 public:
  virtual ~pmGui(void) {}

  /// shows a one-line message
  virtual void showStatus(const char *message) = 0;

  /** handles events and redraws. Called often from the main loop, but not
   * during an evaluation.
   */
  virtual void update(void) = 0;
};

/** Creates the display. Returns NULL if there is none; the population manager
 * then just runs without it.
 */
std::unique_ptr<pmGui> createPmGui(int argc, char *argv[], pmObject *obj,
                                   const char *paramFilename);

#endif /* INCpmGui_h */
