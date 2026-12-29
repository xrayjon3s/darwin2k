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

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <configuration.h>

#include <jointControl.h>

#include <algorithm>

namespace viewer {

bool JointControl::hasLimits(void) const {
  return joint_->useLimits(dof_) != 0;
}

bool JointControl::isAngle(void) const {
  return joint_->type == joint::REVOLUTE;
}

double JointControl::min(void) const {
  if (hasLimits()) return joint_->min(dof_);
  return isAngle() ? -M_PI : -1;
}

double JointControl::max(void) const {
  if (hasLimits()) return joint_->max(dof_);
  return isAngle() ? M_PI : 1;
}

double JointControl::value(void) const { return joint_->pos(dof_); }

void JointControl::setValue(double value) {
  if (hasLimits()) value = std::min(std::max(value, min()), max());
  joint_->pos(dof_) = value;
  cfg_->enforceConstraints();
  cfg_->updatePose();
}

std::vector<std::vector<JointControl>> jointControls(configuration *cfg) {
  std::vector<std::vector<JointControl>> chains(cfg->numChains());
  for (int i = 0; i < cfg->numChains(); i++) {
    serialChain *chain = cfg->getChain(i);
    for (int j = 0; j < chain->numJoints(); j++) {
      joint *jt = chain->getJoint(j);
      for (int dof = 0; dof < jt->dim(); dof++) {
        std::string name = "Joint " + std::to_string(j);
        if (jt->dim() > 1) name += "." + std::to_string(dof);
        chains[i].emplace_back(cfg, jt, dof, name);
      }
    }
  }
  return chains;
}

}  // namespace viewer
