#ifndef INCconstants_h
#define INCconstants_h

#ifdef SGI
// keyboard controls
#define KEY_A 36
#define KEY_B 58
#define KEY_C 41
#define KEY_D 43
#define KEY_E 44
#define KEY_F 51
#define KEY_G 60
#define KEY_H 59
#define KEY_I 75
#define KEY_J 67
#define KEY_K 74
#define KEY_L 83
#define KEY_M 66
#define KEY_N 57
#define KEY_O 76
#define KEY_P 85
#define KEY_Q 29
#define KEY_R 53
#define KEY_S 35
#define KEY_T 52
#define KEY_U 68
#define KEY_V 50
#define KEY_W 37
#define KEY_X 42
#define KEY_Y 61
#define KEY_Z 34
#define KEY_SPACE 49

#else ifdef LINUX
#define KEY_P 33
#define KEY_A 38
#define KEY_W 25
#define KEY_S 39
#endif

// arcball controls
#define NODRAG 0
#define SPIN   1
#define DOLLY  2
#define ZOOM   3

// Internal constants
enum {
  LIGHT_0, LIGHT_1, POS_X_WALL, NEG_Z_WALL
};
const GLfloat light0_position[] = {0.1, 0.1, 1, 0};
const GLfloat light0_ambient[]  = {0.1, 0.1, 0.1, 1};
const GLfloat light0_diffuse[]  = {0.7, 0.7, 0.7, 1};
const GLfloat light0_specular[]  = {0.5, 0.5, 0.3, 1};

//const GLfloat light1_position[] = {0, 30, 0, 0};
const GLfloat light1_position[] = {0.5, 0.5, 1, 0};
const GLfloat light1_ambient[]  = {0.3, 0.3, 0.3, 1};
const GLfloat light1_diffuse[]  = {1.0, 1.0, 1.0, 1};
const GLfloat light1_specular[]  = {0.8, 0.8, 0.8, 1};

const GLfloat material_ambient[]  = {0.2, 0.2, 0.2, 1.0};
const GLfloat material_diffuse[]  = {0.5, 0.5, 0.5, 1.0};
const GLfloat material_specular[] = {0.9, 0.9, 0.9, 1.0};
const GLfloat material_shiny    = 90.0;
const GLfloat material_dull    = 0.0;

const GLfloat material_low_diffuse[] = {0.2, 0.2, 0.2, 1.0};
const GLfloat material_no_specular[] = {0.0, 0.0, 0.0, 1.0};

#endif /* INCconstants_h */
