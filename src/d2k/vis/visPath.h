#ifndef INCvisPath_h
#define INCvisPath_h

class path;
class SoSeparator;
class SoPointSet;
class SoLineSet;
class SoCoordinate3;
class SoMaterial;
class SoDrawStyle;

class pointDisplay {
public:
  SoSeparator *sep;
  SoCoordinate3 *coords;
  SoPointSet *pointSet;
  SoMaterial *material;

  pointDisplay(void);
  ~pointDisplay(void);

  void addPoint(triple &p);
};

class pathDisplay {
public:
  SoSeparator *sep;
  SoCoordinate3 *coords;
  SoLineSet *lineSet;
  SoPointSet *pointSet;
  SoDrawStyle *style;
  SoMaterial *material;
  path *p;

  pathDisplay(path *P = NULL);
  ~pathDisplay(void);

  void setPath(path *P);
  int update(void);
};


#endif /* INCvisPath_h */
