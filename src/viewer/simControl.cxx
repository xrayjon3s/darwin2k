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

#include <simControl.h>

namespace viewer {

void SimControl::setPaused(bool paused) {
  paused_ = paused;
  step_ = false;
}

void SimControl::step(void) {
  paused_ = true;
  step_ = true;
}

bool SimControl::proceed(void) {
  if (quit_ || !paused_) return true;
  bool step = step_;
  step_ = false;
  return step;
}

bool RateLimiter::ready(double now) {
  if (now >= last_ && now - last_ < interval_) return false;
  last_ = now;
  return true;
}

double Pacer::nextStep(double simulationTime, double now) {
  double next = offset_ + simulationTime;
  if (!running_ || simulationTime < lastTime_ || next < now) {
    offset_ = now - simulationTime;
    next = now;
  }
  running_ = true;
  lastTime_ = simulationTime;
  return next;
}

}  // namespace viewer
