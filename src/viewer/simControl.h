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

#ifndef INCsimControl_h
#define INCsimControl_h

namespace viewer {

/// What the user wants the simulation to do: run, pause, step, or quit
class SimControl {
 public:
  bool paused(void) const { return paused_; }
  bool quitRequested(void) const { return quit_; }

  void setPaused(bool paused);

  /// pauses after one more step
  void step(void);
  void requestQuit(void) { quit_ = true; }

  /** Returns whether the simulation should go on now, either with its next
   * step or because it has to end. Uses up the step requested by step().
   */
  bool proceed(void);

 private:
  bool paused_ = false;
  bool step_ = false;
  bool quit_ = false;
};

/// Limits how often something is done
class RateLimiter {
 public:
  /// interval in seconds
  explicit RateLimiter(double interval) : interval_(interval) {}

  /** Returns true if the interval has passed since the last time that this
   * returned true. now is in seconds.
   */
  bool ready(double now);

 private:
  double interval_;
  double last_ = -1e30;
};

/// Slows a simulation down to real time
class Pacer {
 public:
  /** Returns the clock time at which to go on from the given time of the
   * simulation. Does not try to catch up if the simulation was too slow.
   */
  double nextStep(double simulationTime, double now);

  /// starts over, e.g. after a pause
  void reset(void) { running_ = false; }

 private:
  bool running_ = false;
  double offset_ = 0;  // clock time - simulation time
  double lastTime_ = 0;
};

}  // namespace viewer

#endif /* INCsimControl_h */
