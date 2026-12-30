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

#ifndef INClogBuffer_h
#define INClogBuffer_h

#include <cstddef>
#include <deque>
#include <string>

namespace viewer {

/// The most recent lines of the log
class LogBuffer {
 public:
  explicit LogBuffer(std::size_t maxLines = 5000) : maxLines_(maxLines) {}

  /// adds text, which can be part of a line or several lines
  void append(const char *text);
  void clear(void) { lines_.clear(); }

  /// the last line may be incomplete
  const std::deque<std::string> &lines(void) const { return lines_; }

 private:
  std::size_t maxLines_;
  std::deque<std::string> lines_;
  bool startLine_ = true;
};

/** Returns the buffer that receives everything printed with logPrintf() from
 * the first call of this function on.
 */
LogBuffer &sharedLog(void);

}  // namespace viewer

#endif /* INClogBuffer_h */
