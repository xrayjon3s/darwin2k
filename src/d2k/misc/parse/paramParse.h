#ifndef paramParseh
#define paramParseh

/*****************************************************************************
 * $Revision: 1.1.1.1 $
 *     $Date: 2000/09/07 21:21:47 $
 *   $Author: xrayjones $
 *                           ******************************
 *                           *      Copyright (C) 1995    *   
 *                           * Carnegie Mellon University *
 *                           *      All Rights Reserved   *
 *                           ******************************
 *
 * PROJECT:	Automated Loading System (ALS)
 * 
 * FILE:	paramParse.h
 *
 * DESCRIPTION:	header file for paramParse src code
 *
 * HISTORY:
 *
 * $Log: paramParse.h,v $
 * Revision 1.1.1.1  2000/09/07 21:21:47  xrayjones
 * Initial import.
 *
 *
 * Revision 1.3  2000/05/31 04:12:07  blah
 * added getTriple, getQuaternion, and corresponding macros
 *
 * Revision 1.2  2000/02/16 21:06:42  blah
 * fixed imakefiles for linux use
 *
 * Revision 1.1  2000/02/16 08:58:39  blah
 * first commit
 *
 * Revision 1.1  2000/02/08 17:22:56  blah
 * adding files for initial import.
 *
 * Revision 1.1  1997/04/09 14:57:43  mccall
 * Initial release of paramParse et al.
 *
 *****************************************************************************/
/*****************************************************************************
 * INCLUDES
 *****************************************************************************/


/*****************************************************************************
 * DEFINES
 *****************************************************************************/

#define PARSER_STR_LEN  80	/* max string length */
#define PARSER_ENUM_VAL 20	/* max num of enumerated values */
#define PARSER_MAX_PARAMS 200   /* max num of parsed variables */

class ptrList;
class triple;
class quaternion;

/*****************************************************************************
 * STRUCTS & TYPEDEFS
 *****************************************************************************/

class parserContext {
public:
  char name[80];
  parserContext *next;
};

class parserToken {
public:
  int  type;
  char token[PARSER_STR_LEN];
};

typedef union {
  double d;
  int    i;
  char   c[PARSER_STR_LEN];
} parserValue;

class parserSymbol {
public:
  parserToken token;
  int        numVals;	/* number of values of enumerated type */
  parserToken enums[PARSER_ENUM_VAL];	/* the value names in the enum type */
  parserValue val;	/* the value of the parameter */
  parserSymbol *next;
};

class paramParser {
  enum {Floating, Integer, Enum, Char, String, Symbol, Ocurly, Ccurly, 
	Osquare, Csquare, Oround, Cround, Plus, Minus, Times, Divide, 
	Comma, Equal, Semi, Hash, End};

  parserSymbol *globalContext;
  parserContext *contextName;
  parserSymbol *contextHead;
  ptrList *tableList;
  parserSymbol *symList;
  
  int getToken(FILE* f, parserToken *t);
  parserSymbol *lookupVal(const char *name);
  int parseStatements(FILE *in, parserToken *t);
  int parseEquals(FILE* f);
  int parseVarName(FILE* f);
  int parseEnumList(FILE* f);
  int parseSemi(FILE* f);
  int parseArrayLen(FILE* f);  
  int getValue(parserToken *t, int* ival, double* dval);
  int parseArithExp(FILE* f);
  int parseInt(FILE* f);
  int parseFloat(FILE* f);
  int parseDouble(FILE* f);
  int parseEnum(FILE* f);
  int parseChar(FILE* f);

  int setContext(const char *ctxName);
  parserSymbol *getSymbol(const char *name, int type);
  void printParsePosition(void);
  void freeSymbols(void);

public:
  paramParser(void);
  ~paramParser(void);
  
  int parseFile(const char* filename);
  int getInt(const char*, int &val, int quiet = 0);
  int getFloat(const char*, float &val, int quiet = 0);
  int getDouble(const char*, double &val, int quiet = 0);
  int getChar(const char*, char &val, int quiet = 0);
  int getString(const char*, const char *&val, int quiet = 0);
  int getEnum(const char*, int &val, int quiet = 0);
  int getTriple(const char *, triple &val, int quiet = 0);
  int getQuaternion(const char *, quaternion &val, int quiet = 0);

  int pushContext(const char *context);
  int popContext(void);
};

#define GET_INT(var) getInt(#var, var)
#define GET_FLOAT(var) getFloat(#var, var)
#define GET_DOUBLE(var) getDouble(#var, var)
#define GET_CHAR(var) getChar(#var, var)
#define GET_STRING(var) getString(#var, var)
#define GET_ENUM(var) getEnum(#var, var)
#define GET_TRIPLE(var) getTriple(#var, var)
#define GET_QUATERNION(var) getQuaternion(#var, var)

#define QGET_INT(var) getInt(#var, var, 1)
#define QGET_FLOAT(var) getFloat(#var, var, 1)
#define QGET_DOUBLE(var) getDouble(#var, var, 1)
#define QGET_CHAR(var) getChar(#var, var, 1)
#define QGET_STRING(var) getString(#var, var, 1)
#define QGET_ENUM(var) getEnum(#var, var, 1)
#define QGET_TRIPLE(var) getTriple(#var, var, 1)
#define QGET_QUATERNION(var) getQuaternion(#var, var, 1)

#endif  



