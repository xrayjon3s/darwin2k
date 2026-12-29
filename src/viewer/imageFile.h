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

#ifndef INCimageFile_h
#define INCimageFile_h

#include <string>
#include <vector>

namespace viewer {

/// name of a frame of an animation, e.g. evalAnim00012.ppm
std::string frameFilename(const std::string &baseName, int frame);

/// adds .ppm to a file name unless it is there already
std::string imageFilename(const std::string &name);

/// name of the depth image that belongs to a color image: .pgm for .ppm
std::string depthFilename(const std::string &imageName);

/// turns an image upside down; OpenGL starts with the bottom row
void flipRows(std::vector<char> *pixels, int rowSize);

}  // namespace viewer

#endif /* INCimageFile_h */
