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

#ifndef INCjointControl_h
#define INCjointControl_h

#include <string>
#include <vector>

class configuration;
class joint;

namespace viewer {

/// One degree of freedom of a joint in a configuration
class JointControl {
 public:
  JointControl(configuration *cfg, joint *jt, int dof, const std::string &name)
      : cfg_(cfg), joint_(jt), dof_(dof), name_(name) {}

  const std::string &name(void) const { return name_; }

  /// limits, or a useful range for joints without limits
  double min(void) const;
  double max(void) const;

  /// true for angles; the value is in radians
  bool isAngle(void) const;
  double value(void) const;

  /// moves the joint within its limits, and the configuration with it
  void setValue(double value);

 private:
  bool hasLimits(void) const;

  configuration *cfg_;
  joint *joint_;
  int dof_;
  std::string name_;
};

/// the degrees of freedom of each serial chain of a configuration
std::vector<std::vector<JointControl>> jointControls(configuration *cfg);

}  // namespace viewer

#endif /* INCjointControl_h */
