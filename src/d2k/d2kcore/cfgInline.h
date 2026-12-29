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
// CVS ID:
//   $Id: cfgInline.h,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: cfgInline.h,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//   Revision 1.7  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCcfgInline_h
#define INCcfgInline_h

inline void toolModule::getWorldCoords(triple &xworld,
                                       quaternion &qworld) const {
  xworld = tcpPart->l->T(xlink);
  qworld = tcpPart->l->Q * qlink;
}

inline triple toolModule::getWorldPt(void) const {
  return tcpPart->l->T(xlink);
}

inline connector *module::getConnector(int i) { return as->getConnector(i); }

inline const connector *module::getConnector(int i) const {
  return as->getConnector(i);
}

inline int configuration::baseIsMobile(void) const {
  return (base->isBase() && (baseType != baseModule::FIXED_BASE) &&
          (mode != CHAINS_ONLY));
}

inline double configuration::maxVel(joint *jt, int jdim) const {
  return ((dofModule *)(jt->owner))->maxVel(jt, jdim);
}

inline double configuration::power(joint *jt, int jdim) const {
  return ((dofModule *)(jt->owner))->power(jt, jdim);
}

inline double configuration::maxTorque(joint *jt, int jdim,
                                       int isBraking) const {
  return ((dofModule *)(jt->owner))->maxTorque(jt, jdim, isBraking);
}

inline int configuration::isPassive(joint *jt, int jdim) const {
  return ((dofModule *)(jt->owner))->isPassive(jt, jdim);
}

inline double configuration::contTorque(joint *jt, int jdim) const {
  return ((dofModule *)(jt->owner))->contTorque(jt, jdim);
}

#endif /* INCcfgInline_h */
