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

#include <logBuffer.h>

#include <cstring>

#include <log.h>

namespace viewer {

void LogBuffer::append(const char *text) {
  while (*text) {
    const char *end = std::strchr(text, '\n');
    std::size_t length = end ? end - text : std::strlen(text);
    if (startLine_ || lines_.empty()) lines_.emplace_back();
    lines_.back().append(text, length);
    startLine_ = end != nullptr;
    text += end ? length + 1 : length;
  }
  while (lines_.size() > maxLines_) lines_.pop_front();
}

LogBuffer &sharedLog(void) {
  // Never deleted, since destructors of other objects may still print.
  static LogBuffer *buffer = [] {
    setLogHook([](const char *text) { sharedLog().append(text); });
    return new LogBuffer;
  }();
  return *buffer;
}

}  // namespace viewer
