#ifndef INCtestShapes_h
#define INCtestShapes_h

class part;
class triple;
class assembly;

/*IvRigidBody *addShape(SoSeparator *sep);*/
SoSeparator *readShape(const char *fname);


Polyhedron *createBlock(triple dim, triple offset);
part *createBlockPart(triple dim);
assembly *createAngledBeam(triple dim1, triple dim2, 
			   double rx);
assembly *createTestChain(void);
assembly *makeElbowJoint(double w, double h, double l);
assembly *makeChain(int numLinks, double w, double h, double l);

part *makeBoxBeam(double len, double iw, double ow, double ih, double oh);
assembly *makeTelescopingBeam(double l1, double l2,
			      double iw, double ow, 
			      double ih, double oh);
assembly *makeArm(void);
assembly *makeArm2(int addGripper = 0, part **gripperBase = NULL, 
		   triple *gripperCenter = NULL);
assembly *makeGripper(triple &gripperCenter);
assembly *gripperTest(void);


#define SHOULDER_BASE "shoulderBase"
#define SHOULDER_TIP "shoulderTip"
#define ELBOW_BASE "elbowBase"
#define ELBOW_TIP "elbowTip"
#define BEAM_BASE "beamBase"
#define BEAM_TIP "beamTip"
#define GRIPPER_BASE "gripperBase"
#define GRIPPER_JAW "gripperJaw"

#endif /* INCtestShapes_h */
