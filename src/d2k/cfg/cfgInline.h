#ifndef INCcfgInline_h
#define INCcfgInline_h

inline void toolModule::getWorldCoords(triple &xworld, 
				       quaternion &qworld) const {
  xworld = tcpPart->l->T(xlink);
  qworld = tcpPart->l->Q*qlink;
}

inline triple toolModule::getWorldPt(void) {
  return tcpPart->l->T(xlink);
}

inline connector *module::getConnector(int i) { 
  return as->getConnector(i); 
}

inline const connector *module::getConnector(int i) const { 
  return as->getConnector(i); 
}

inline int configuration::baseIsMobile(void) const {
  return (base->isBase() && (baseType != baseModule::FIXED_BASE) 
	  && (mode != CHAINS_ONLY));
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
