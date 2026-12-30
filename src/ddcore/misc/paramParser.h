#ifndef paramParserh
#define paramParserh

/*MAKEDOC++ */

#include <stdio.h>

#include <vector>

#ifdef D2K_INTERNAL
#include <containers.h>
#else
#include <darwin2k/containers.h>
#endif

class triple;
class quaternion;

/** Environment containing parameter values.  The environment is
 *   separated into a list of "contexts" which may be selected by
 *   "push"ing and "pop"ing operations.
 */
class paramEnv {
 public:
  virtual ~paramEnv(void){};

  /** Gets the value of an integer variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getInt(const char *varName, int &val, int quiet = 0) = 0;

  /** Gets the value of a float variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getFloat(const char *varName, float &val, int quiet = 0) = 0;

  /** Gets the value of an double variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getDouble(const char *varName, double &val, int quiet = 0) = 0;

  /** Gets the value of an char variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getChar(const char *varName, char &val, int quiet = 0) = 0;

  /** Gets the value of a string variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   * NOTE: the user should either use the value the pointer before the
   * next call to paramEnv::get*, or copy the string to other storage for
   * later use.  If there was no string with the given name, then a message
   * will be printed (if quiet is non-zero), and the function returns 0.
   */
  virtual int getString(const char *varName, const char *&val,
                        int quiet = 0) = 0;

  /** Gets the value of an enum variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getEnum(const char *varName, int &val, int quiet = 0) = 0;

  /** Gets the value of a triple variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getTriple(const char *varName, triple &val, int quiet = 0) = 0;

  /** Gets the value of a quaternion variable in the current context.
   * Returns 1 if such a value is found.  If not then a message will
   * be printed if quiet is non-zero, and the function returns 0.
   */
  virtual int getQuaternion(const char *varName, quaternion &val,
                            int quiet = 0) = 0;

  /** pushes the current context and sets the context to the given
   * value.  Subsequent calls to one of the get* methods will
   * only look up symbols in the supplied context and the global
   * context.
   * @returns Returns 1 if the specified context was found, 0 if not.
   */
  virtual int pushContext(const char *context, int quiet = 0) = 0;

  /** pops the top context off the context stack and sets the current
   * context to it.  Returns 1 if there was a context on the stack,
   * or 0 if not. */
  virtual int popContext(void) = 0;

/**@name Wrappers for paramEnv::get*() methods
 * When a variable has the same name in the source file as in the
 * environment, these macros can simplify reading their values from
 * the parser.  The GET_*() macros will print error messages if their
 * variables are not specified in the environment, while QGET_*() is
 * quiet and prints no messages.  An example of using these macros:
 * <pre>

 int setMyVariables(paramEnv *paramvals) {
   int myInt;
   quaternion myQuaternion;
   double myOptionalDouble;
   int retval = 1;

   // read the required variables
   retval &= paramvals->GET_INT(myInt);
   retval &= paramvals->GET_INT(myQuaternion);

   // read the optional variable; don't complain if we
   // can't read it
   paramvals->QGET_DOUBLE(myOptionalDouble);

   if (!retval) {
     logError("parseMyVariables");
     logPrintf("  problems reading variables\n");
   }
   return retval;
 }
 </pre>
 * */
//@{

/// wrapper for paramEnv::getInt
#define GET_INT(var) getInt(#var, var)

/// wrapper for paramEnv::getFloat
#define GET_FLOAT(var) getFloat(#var, var)

/// wrapper for paramEnv::getDouble
#define GET_DOUBLE(var) getDouble(#var, var)

/// wrapper for paramEnv::getChar
#define GET_CHAR(var) getChar(#var, var)

/// wrapper for paramEnv::getString
#define GET_STRING(var) getString(#var, var)

/// wrapper for paramEnv::getEnum
#define GET_ENUM(var) getEnum(#var, var)

/// wrapper for paramEnv::getTriple
#define GET_TRIPLE(var) getTriple(#var, var)

/// wrapper for paramEnv::getQuaternion
#define GET_QUATERNION(var) getQuaternion(#var, var)

/// wrapper for paramEnv::getInt that doesn't print errors
#define QGET_INT(var) getInt(#var, var, 1)

/// wrapper for paramEnv::getFloat that doesn't print errors
#define QGET_FLOAT(var) getFloat(#var, var, 1)

/// wrapper for paramEnv::getDouble that doesn't print errors
#define QGET_DOUBLE(var) getDouble(#var, var, 1)

/// wrapper for paramEnv::getChar that doesn't print errors
#define QGET_CHAR(var) getChar(#var, var, 1)

/// wrapper for paramEnv::getString that doesn't print errors
#define QGET_STRING(var) getString(#var, var, 1)

/// wrapper for paramEnv::getEnum that doesn't print errors
#define QGET_ENUM(var) getEnum(#var, var, 1)

/// wrapper for paramEnv::getTriple that doesn't print errors
#define QGET_TRIPLE(var) getTriple(#var, var, 1)

/// wrapper for paramEnv::getQuaternion that doesn't print errors
#define QGET_QUATERNION(var) getQuaternion(#var, var, 1)
  //@}
};

#define PARSER_STR_LEN 80     /* max string length */
#define PARSER_ENUM_VAL 20    /* max num of enumerated values */
#define PARSER_MAX_PARAMS 200 /* max num of parsed variables */

class parserContext {
 public:
  char name[80];
  parserContext *next;
};

class parserToken {
 public:
  int type;
  char token[PARSER_STR_LEN];
};

typedef union {
  double d;
  int i;
  char c[PARSER_STR_LEN];
} parserValue;

class parserSymbol {
 public:
  parserToken token;
  int numVals;                        /* number of values of enumerated type */
  parserToken enums[PARSER_ENUM_VAL]; /* the value names in the enum type */
  parserValue val;                    /* the value of the parameter */
  parserSymbol *next = NULL;
};

/** parser for C-like parameter files, or 'p-files'. */
class paramParser : public paramEnv {
  enum {
    Floating,
    Integer,
    Enum,
    Char,
    String,
    Symbol,
    Ocurly,
    Ccurly,
    Osquare,
    Csquare,
    Oround,
    Cround,
    Plus,
    Minus,
    Times,
    Divide,
    Comma,
    Equal,
    Semi,
    Hash,
    End
  };

  parserSymbol *globalContext;
  parserContext *contextName;
  parserSymbol *contextHead;
  std::vector<parserSymbol *> *tableList;
  parserSymbol *symList;

  int getToken(FILE *f, parserToken *t);
  parserSymbol *lookupVal(const char *name);
  int parseStatements(FILE *in, parserToken *t);
  int parseEquals(FILE *f);
  int parseVarName(FILE *f);
  int parseEnumList(FILE *f);
  int parseSemi(FILE *f);
  int parseArrayLen(FILE *f);
  int getValue(parserToken *t, int *ival, double *dval);
  int parseArithExp(FILE *f);
  int parseInt(FILE *f);
  int parseFloat(FILE *f);
  int parseDouble(FILE *f);
  int parseEnum(FILE *f);
  int parseChar(FILE *f);

  int setContext(const char *ctxName);
  parserSymbol *getSymbol(const char *name, int type);
  void printParsePosition(void);
  void freeSymbols(void);

 public:
  paramParser(void);
  ~paramParser(void);

  /// parses the given file
  int parseFile(const char *filename);

  /** Gets the value of an integer variable from a parsed p-file.
   * If an integer variable with the given name was in the p-file,
   * the value of the variable is returned in val and the function
   * returns 1. If not then a message will be printed if
   * quiet is non-zero, and the function returns 0.
   */
  int getInt(const char *varName, int &val, int quiet = 0);

  /** Gets the value of a float variable from a parsed p-file.
   * If a float variable with the given name was in the p-file,
   * the value of the variable is returned in val and the function
   * returns 1. If not then a message will be printed if
   * quiet is non-zero, and the function returns 0. */
  int getFloat(const char *varName, float &val, int quiet = 0);

  /** Gets the value of an double variable from a parsed p-file.
   * If an double variable with the given name was in the p-file,
   * the value of the variable is returned in val and the function
   * returns 1. If not then a message will be printed if
   * quiet is non-zero, and the function returns 0. */
  int getDouble(const char *varName, double &val, int quiet = 0);

  /** Gets the value of an char variable from a parsed p-file.
   * If an char variable with the given name was in the p-file,
   * the value of the variable is returned in val and the function
   * returns 1. If not then a message will be printed if
   * quiet is non-zero, and the function returns 0. */
  int getChar(const char *varName, char &val, int quiet = 0);

  /** Gets the value of a string variable from a parsed p-file.
   * If an char[] variable with the given name was in the p-file,
   * val is set to a pointer to an internal buffer containing the
   * string, and the function returns 1.  NOTE: the user should
   * either use the value the pointer before the next call to
   * paramEnv::get*, or copy the string to other storage for
   * later use.  If there was no string with the given name, then a message
   * will be printed (if quiet is non-zero), and the function returns 0.
   */
  int getString(const char *varName, const char *&val, int quiet = 0);

  /** Gets the value of an enum variable from a parsed p-file.
   * If an enum variable with the given name was in the p-file,
   * the value of the variable is returned in val and the function
   * returns 1. If not then a message will be printed if
   * quiet is non-zero, and the function returns 0. */
  int getEnum(const char *varName, int &val, int quiet = 0);

  /** Gets the value of a triple variable from a parsed p-file.
   * If varName is 'myTriple', then in the p-file the value for
   * myTriple should be specified as:
   * <pre>

   double myTripleX = 1.0;
   double myTripleY = 2.0;
   double myTripleZ = 3.0;
   </pre>
   * Any of the components specified in the file will be copied
   * into val, but the function will return 1 only if all
   * three components were specified.
   * @return Returns 1 if all three components were read, 0 if not.
   */
  int getTriple(const char *varName, triple &val, int quiet = 0);

  /** Gets the value of a quaternion variable from a parsed p-file.
   * If varName is 'myQuaternion', then in the p-file the value for
   * myQuaternion should be specified as:
   * <pre>

   double myQuaternionR = 0.7071;
   double myQuaternionI = 0.7071;
   double myQuaternionJ = 0;
   double myQuaternionK = 0;
   </pre>
   * Any of the components specified in the file will be copied
   * into val, but the function will return 1 only if all
   * four components were specified.  The quaternion is normalized
   * before returning.
   * @return Returns 1 if all four components were read, 0 if not.
   */
  int getQuaternion(const char *varName, quaternion &val, int quiet = 0);

  /** pushes the current context and sets the context to the given
   * value.  Subsequent calls to one of the get* methods will
   * only look up symbols in the supplied context and the global
   * context.  To define a context in the p-file, the syntax is:
   * <pre>#myContext</pre>  All variable definition until the next
   * context definition will then belong to the indicated context
   * (myContext in this example).  The global context consist of
   * all variables declared between the beginning of the file and
   * the first context definition.
   * @returns Returns 1 if the specified context was found, 0 if not.
   */
  int pushContext(const char *context, int quiet = 0);

  /** pops the top context off the context stack and sets the current
   * context to it.  Returns 1 if there was a context on the stack,
   * or 0 if not. */
  int popContext(void);
};

#endif
