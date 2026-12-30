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

#include <imageFile.h>

#include <algorithm>
#include <cstdio>

namespace viewer {

static const std::string kExtension = ".ppm";

static bool hasExtension(const std::string &name) {
  return name.size() >= kExtension.size() &&
         name.compare(name.size() - kExtension.size(), std::string::npos,
                      kExtension) == 0;
}

std::string frameFilename(const std::string &baseName, int frame) {
  char number[20];
  std::snprintf(number, sizeof(number), "%05d", frame);
  return baseName + number + kExtension;
}

std::string imageFilename(const std::string &name) {
  return hasExtension(name) ? name : name + kExtension;
}

std::string depthFilename(const std::string &imageName) {
  std::string name = imageFilename(imageName);
  name[name.size() - 2] = 'g';
  return name;
}

void flipRows(std::vector<char> *pixels, int rowSize) {
  if (rowSize <= 0) return;
  auto begin = pixels->begin();
  std::size_t rows = pixels->size() / rowSize;
  for (std::size_t i = 0; i < rows / 2; i++) {
    std::swap_ranges(begin + i * rowSize, begin + (i + 1) * rowSize,
                     begin + (rows - 1 - i) * rowSize);
  }
}

}  // namespace viewer
