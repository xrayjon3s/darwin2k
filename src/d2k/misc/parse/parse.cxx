/*****************************************************************************
 * $Revision: 1.2 $
 *     $Date: 2000/10/13 21:02:58 $
 *   $Author: xrayjones $
 *                           ******************************
 *                           *      Copyright (C) 1995    *   
 *                           * Carnegie Mellon University *
 *                           *      All Rights Reserved   *
 *                           ******************************
 *
 * PROJECT:	Automated Loading System (ALS)
 * 
 * FILE:	parse.c
 *
 * DESCRIPTION: functions which parse a file
 *
 * HISTORY:
 *
 * $Log: parse.cxx,v $
 * Revision 1.2  2000/10/13 21:02:58  xrayjones
 * Moved global variables into misc/parse/globals.{cxx,h}
 *
 * Revision 1.1.1.1  2000/09/07 21:21:47  xrayjones
 * Initial import.
 *
 *
 * Revision 1.6  2000/05/31 04:14:34  blah
 * getQuaternion() now normalizes the value before returning it.
 *
 * Revision 1.4  2000/04/24 16:52:49  blah
 * Prints default value if variable is not read.
 *
 * Revision 1.3  2000/03/11 20:56:29  blah
 * small merges
 *
 * Revision 1.2  2000/02/16 21:06:43  blah
 * fixed imakefiles for linux use
 *
 * Revision 1.1  2000/02/16 08:58:39  blah
 * first commit
 *
 * Revision 1.1  2000/02/08 17:22:57  blah
 * adding files for initial import.
 *
 * Revision 1.1  1997/04/09 14:57:44  mccall
 * Initial release of paramParse et al.
 *
 *****************************************************************************/
/*****************************************************************************
 * INCLUDES
 *****************************************************************************/
#include <systemIncs.h>
#include <log.h>
#include <globals.h>

#include <ctype.h>
#include <paramParse.h>
#include <ptrList.h>
#include <matrix.h>

static char scratch[200];
/*****************************************************************************
 * PRIVATE FUNCTIONS
 *****************************************************************************/

/*****************************************************************************
 *  FUNCTION:    	getToken
 *  DESCRIPTION: 	returns a parsed token
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

void paramParser::printParsePosition(void) {
  if (symList) {
    logPrintf("error parsing file, at or after variable %s in group %s\n",
	   symList->token.token,
	   contextHead->token.token[0] ? contextHead->token.token :
	   "<global>");
  } else {
    logPrintf("error parsing file, near beginning of context %s\n",
	   contextHead->token.token[0] ? contextHead->token.token :
	   "<global>");
  }
}

int paramParser::getToken(FILE* f, parserToken * t) {
  int i;
  int c;
  int loop;

  //
  // while there is a space or the start of a comment
  // handle appropriately until another character is found
  //
  while (isspace((c = fgetc(f))) || c == '/') {
    // skip all white space
    if (isspace(c)) {
      while(isspace(c = fgetc(f)));

      // put back the last character we read 
      ungetc(c, f);
    } else if (c == '/') {

      // else skip everything in between the comment markers
      // check if it's a division symbol
      if ((c = fgetc(f)) != '*') {
	ungetc(c, f);
	      
	t->type = Divide;
	return 1;
      }
	  
      loop = 1;
	  
      while (loop) {
	// if a star
	if ((c = fgetc(f)) == '*') {
	  // check if it's the end
	  if ((c = fgetc(f)) == '/' ) {
	    loop = 0;
	  } else {
	    // put it back
	    ungetc(c, f);
	  }
	}
      }
    }
  }

  // end of file check
  if (c == EOF) {
    t->type = End;
    return 1;
  }

  i = 0;

  t->token[i++] = c;

  if (c == '{') { 
    // Open Curly
    t->type = Ocurly;
  } else if (c == '}') { 
    // Closed Curly
    t->type = Ccurly;
  } else if (c == '[') {
    // Open Square
    t->type = Osquare;
  } else if (c == ']') { 
    // Closed Square
    t->type = Csquare;
  } else if (c == '(') {
    // Open Round
    t->type = Oround;
  } else if (c == ')') { 
    // Closed Round
    t->type = Cround;
  } else if (c == '+') {
    // Plus
    t->type = Plus;
  } else if (c == '-') {

    // Minus or negative sign
    c = fgetc(f);

    if (isdigit(c)) {
      t->token[i++] = c;
      t->type = Integer;
      
      // check for a decimal point
      while ((c = fgetc(f)) == '.' || isdigit(c)) { 
	if (c == '.') {
	  t->type = Floating;
	}
	t->token[i++] = c; 
      }

      // check for an exponent
      if (c == 'e' || c == 'E') {
	t->type = Floating; 
	t->token[i++] = c; 
	
	while((c = fgetc(f)) == '+' || c == '-' || isdigit(c)) {
	  t->token[i++] = c; 
	}
      }

      // put back the last character read
      ungetc(c, f);

      t->token[i] = '\0';
    } else {
      ungetc(c, f);

      t->type = Minus;	
    }
  } else if (c == '*') {
    // Times
    t->type = Times;
  }

  else if (c == ',') {
    // Comma
    t->type = Comma;
  } else if (c == '=') { 
    // Equal 
    t->type = Equal;
  } else if (c == ';') { 
    // Semicolon
    t->type = Semi;
  } else if (c == '#') { 


    // Hash signifying module's private section
    t->type = Hash;
  } else if (isdigit(c)) {
    // Integer or Float
    t->type = Integer;
      
    // check for a decimal point
    while ((c = fgetc(f)) == '.' || isdigit(c)) { 
      if (c == '.') {
	t->type = Floating;
      }
      t->token[i++] = c; 
    }

    // check for an exponent
    if (c == 'e' || c == 'E')	{
      t->type = Floating; 
      t->token[i++] = c; 

      while((c = fgetc(f)) == '+' || c == '-' || isdigit(c)) {
	t->token[i++] = c; 
      }
    }

    // put back the last character read
    ungetc(c, f);

    t->token[i] = '\0';
  } else if (isalpha(c) || c == '_') {
    // Symbol
    // NOTE: This parses only up to a set limit
    while(((c = fgetc(f)) == '_' || isalpha(c) || isdigit(c)) 
	  && i < PARSER_STR_LEN) { 
      t->token[i++] = c; 
    }

    // put back the last character read
    ungetc(c, f);
    t->token[i] = '\0';

    t->type = Symbol;
  } else if (c == '"') {
    // String
    // remove double quote
    i--; 

    while ((c = fgetc(f)) != '"' && i < PARSER_STR_LEN) { 
      t->token[i++] = c; 
    }

    t->token[i] = '\0';
    t->type = String;
  } else {
    logError("paramParser::getToken");
    printParsePosition();
    logPrintf("Unknown type to parse %d\n", c);
    return 0;
  }
  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	lookupVal
 *  DESCRIPTION: 	looks up a value in the symbol table
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

parserSymbol *paramParser::lookupVal(const char *name) {
  parserSymbol *sym;

  for (sym = symList; sym && strcmp(name, sym->token.token); sym = sym->next);

  if (!sym) {
    logPrintf("lookupVal(): Unkown symbol %s\n", name);
    return NULL;
  }

  return sym;
}
  
/*****************************************************************************
 *  FUNCTION:    	parseVarName
 *  DESCRIPTION: 	adds the variable name to the symbol table; pushes
 *			a new symbol onto the current symbol stack
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseVarName(FILE* f) {
  parserToken t;

  if (!getToken(f, &t)) return 0;

  if (t.type != Symbol) {
    logError("paramParser::parseVarName");
    logPrintf("  Expected a variable name, got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  // allocate a new symbol, push it onto the head of the symbol stack,
  // and assign the token to the new symbol
  parserSymbol *newSym = new parserSymbol;
  newSym->next = symList;
  symList = newSym;
  symList->token = t;

  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	parseEquals
 *  DESCRIPTION: 	parses the equals sign
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseEquals(FILE* f) {
  parserToken t;

  if (!getToken(f, &t)) return 0;

  if (t.type != Equal) {
    logError("paramParser::parseEquals");
    logPrintf("  Expected '=', got %s\n", t.token);
    printParsePosition();

    return 0;
  }
  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	parseEnumList
 *  DESCRIPTION: 	adds the enumeration list to the symbol table
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseEnumList(FILE* f) {
  int i;
  int retval = 1;
  parserToken t;

  retval &= getToken(f, &t);

  // this should be an open brace
  if (t.type != Ocurly) {
    logError("paramParser::parseEnumList");
    logPrintf("  Expected '{', got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  while (1) {
    retval &= getToken(f, &t);

    if (t.type != Symbol) {
      logError("paramParser::parseEnumList");
      logPrintf("  Expected a name, got %s\n", t.token);
      printParsePosition();
      return 0;
    }
      
    // put it in the symbol table
    
    i = symList->numVals;
    symList->enums[i] = t;
    symList->numVals++;
     
    // parse the following symbol
    retval &= getToken(f, &t);

    if (t.type == Ccurly) {
      break;
    } else if (t.type != Comma) {
      logError("paramParser::parseEnumList");
      logPrintf("  Expected a comma or '}', got %s\n", t.token);
      printParsePosition();
      return 0;
    }
  }

  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	parseSemi
 *  DESCRIPTION: 	parses the semi colon
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseSemi(FILE* f) {
  parserToken t;

  if (!getToken(f, &t)) return 0;

  if (t.type != Semi) {
    logError("paramParser::parseSemi");
    logPrintf("  Expected a ;, got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  return 1;
}
 
/*****************************************************************************
 *  FUNCTION:    	parseArrayLen
 *  DESCRIPTION: 	parses the length of a string (unused)
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseArrayLen(FILE* f) { 
  int retval = 1;
  parserToken t;

  retval &= getToken(f, &t);

  if (t.type != Integer) {
    logError("paramParser::parseArrayLen");
    logPrintf("  Expected an int, got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  // parse the close bracket
  retval &= getToken(f, &t);

  if (t.type != Csquare) {
    logError("paramParser::parseArrayLen");
    logPrintf("  Expected an ], got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  return retval;
}

/*****************************************************************************
 *  FUNCTION:    	getValue
 *  DESCRIPTION: 	returns the value of a symbol in the symbol table
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getValue(parserToken *t, int* ival, double* dval) {
  // if it's a number, store it away
  if (t->type == Integer) {
    *ival = atoi(t->token);
  } else if (t->type == Floating) {
    *dval = atof(t->token);
  } else if (t->type == Symbol) {
    // look up the value in the symbol table
    // return the symbol table index
    parserSymbol *sym = lookupVal(t->token);

    if (sym) {
      // determine if it's an int or floating point number
      if (sym->token.type == Integer)	{
	*ival = sym->val.i;
      } else {
	*dval = sym->val.d;
      }
    } else {
      return 0;
    }
  } else {
    logPrintf("bad type in paramParser::getValue().\n");
    return 0;
  }

  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	parseArithExp
 *  DESCRIPTION: 	parses a simple arithmetic expression
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseArithExp(FILE* f) {
  parserToken t, op;
  int iFirstVal, iSecVal;
  double dFirstVal, dSecVal;
  int retval = 1;
  
  // get the first value
  retval &= getToken(f, &t);

  retval &= getValue(&t, &iFirstVal, &dFirstVal);

  // get the arithmetic operator
  retval &= getToken(f, &op);

  if (op.type != Plus && op.type != Minus && op.type != Times &&
      op.type != Divide) {
    logError("paramParser::parseArithExp");
    logPrintf("  Unknown arithmetic operator %s\n", op.token);
    printParsePosition();
    return 0;
  }

  // get the second value
  retval &= getToken(f, &t);

  retval &= getValue(&t, &iSecVal, &dSecVal);

  // evaluate the expression
  if (symList->token.type == Integer) {
    if (op.type == Plus) {
      symList->val.i = iFirstVal + iSecVal;
    } else if (op.type == Minus) {
      symList->val.i = iFirstVal - iSecVal;
    } else if (op.type == Times) {
      symList->val.i = iFirstVal * iSecVal;
    } else {
      if (iSecVal == 0) {
	logError("paramParser::parseArithExp");
	logPrintf("  division by 0\n");
	printParsePosition();
	return 0;
      } else {
	symList->val.i = iFirstVal / iSecVal;
      }
    }
  } else {
    if (op.type == Plus) {
      symList->val.d = dFirstVal + dSecVal;
    } else if (op.type == Minus) {
      symList->val.d = dFirstVal - dSecVal;
    } else if (op.type == Times) {
      symList->val.d = dFirstVal * dSecVal;
    } else {
      if (dSecVal == 0.0) {
	logError("paramParser::parseArithExp");
	logPrintf("  division by 0\n");
	printParsePosition();
	return 0;
      } else {
	symList->val.d = dFirstVal / dSecVal;
      }
    }
  }

  // parse the closing paren
  retval &= getToken(f, &t);

  if (t.type != Cround) {
    logError("paramParser::parseArithExp");
    logPrintf("  expected a ), got %s\n", t.token);
    printParsePosition();
    return 0;
  }

  // parse the semi colon
  retval &= parseSemi(f);

  return retval;
}

/*****************************************************************************
 *  FUNCTION:    	parseInt
 *  DESCRIPTION: 	parses an integer
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseInt(FILE* f) {
  int retval = 1;
  parserToken tok;

  // get the variable name
  if (!parseVarName(f)) return 0;

  // reassign the token type to be int
  symList->token.type = Integer;

  // parse the equal sign
  retval &= parseEquals(f);

  // now parse the value
  retval &= getToken(f, &tok);

  // if its an open paren, then this is a simple arithmetic term
  if (tok.type == Oround) {
    retval &= parseArithExp(f);
  } else if (tok.type == Integer) {
    // else it is the integer value
    // assign the value in the symbol table
    symList->val.i = atoi(tok.token);

    // read the last semi colon
    retval &= parseSemi(f);      
  } else {
    logError("paramParser::parseInt");
    logPrintf("  Expected a int or (, got %s\n", tok.token);
    printParsePosition();
    return 0;
  }

  return retval;
}

/*****************************************************************************
 *  FUNCTION:    	parseFloat
 *  DESCRIPTION: 	parses a float
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseFloat(FILE* f) {
  int retval = 1;
  parserToken tok;

  // get variable name
  if (!parseVarName(f)) return 0;

  // reassign the token type to be floating
  symList->token.type = Floating;

  // parse the equal sign
  retval &= parseEquals(f);

  // now parse the value
  retval &= getToken(f, &tok);

  // if it's an open paren, then this is a simple arithmetic term
  if (tok.type == Oround) {
    retval &= parseArithExp(f);
    // else it is the floating point value

  } else if (tok.type == Floating) {

    // assign the value in the symbol table
    symList->val.d = atof(tok.token);
    // read the last semi colon
    retval &= parseSemi(f);      

  } else if (tok.type == Integer) {

    // assign the value in the symbol table
    symList->val.d = (float)atoi(tok.token);
    // read the last semi colon
    retval &= parseSemi(f);      

  } else {
    logError("paramParser::parseFloat");
    logPrintf("  Expected a float or (, got %s\n", tok.token);
    printParsePosition();
    return 0;
  }

  return 1;
}

/*****************************************************************************
 *  FUNCTION:    	parseDouble
 *  DESCRIPTION: 	parses a double
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseDouble(FILE* f) {
  int retval = 1;
  parserToken tok;

  // get the variable name
  if (!parseVarName(f)) return 0;

  // reassign the token type to be floating
  symList->token.type = Floating;

  // parse the equal sign
  retval &= parseEquals(f);

  // now parse the value
  retval &= getToken(f, &tok);

  // if its an open paren, then this is a simple arithmetic term
  if (tok.type == Oround) {
    retval &= parseArithExp(f);
  } else if (tok.type == Floating) {
    // assign the value in the symbol table
    symList->val.d = atof(tok.token);

    // read the last semi colon
    retval &= parseSemi(f);      

  } else if (tok.type == Integer) {
    // assign the value in the symbol table
    symList->val.d = (double)atoi(tok.token);

    // read the last semi colon
    retval &= parseSemi(f);      

  } else {
    logError("paramParser::parseDouble");
    logPrintf("  Expected a double or (, got %s\n", tok.token);
    printParsePosition();
    return 0;
  }

  return retval;
}

/*****************************************************************************
 *  FUNCTION:    	parseEnum
 *  DESCRIPTION: 	parses an enumerated type
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseEnum(FILE* f) {
  int i;
  int retval = 1;
  parserToken tok;

  // get the variable name
  if (!parseVarName(f)) return 0;

  // reassign the token type to be an enum
  symList->token.type = Enum;
  symList->numVals = 0;
  
  // parse the enumeration list
  retval &= parseEnumList(f);

  // parse the equal sign
  retval &= parseEquals(f);

  // now parse the value
  retval &= getToken(f, &tok);

  // this should be a symbol
  if (tok.type != Symbol) {
    logError("paramParser::parseEnum");
    logPrintf("  Expected a name, got %s\n", tok.token);
    printParsePosition();
    return 0;
  }

  // find the appropriate enumeration value
  i = 0;

  while (strcmp(tok.token, symList->enums[i].token)) {
    i++;

    if (i > symList->numVals) {
      logError("paramParser::parseEnum");
      logPrintf("  Unkown enum %s\n", tok.token);
      printParsePosition();
      return 0;
    }
  }

  // assign the value in the symbol table
  symList->val.i = i;

  // read the last semi colon
  retval &= parseSemi(f);
  return retval;
}

/*****************************************************************************
 *  FUNCTION:    	parseChar
 *  DESCRIPTION: 	parses a character
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseChar(FILE* f) {  
  int retval = 1;
  parserToken tok;

  // get the variable name
  if (!parseVarName(f)) return 0;

  // reassign the token type to be a char
  symList->token.type = Char;

  // determine if it's a simple character or an array
  retval &= getToken(f, &tok);

  if (tok.type == Equal) {
    // now parse the value
    retval &= getToken(f, &tok);

    // this should be a symbol
    if (tok.type != Symbol) {
      logError("paramParser::parseChar");
      logPrintf("  Expected a char, got %s\n", tok.token);
      printParsePosition();
      return 0;
    }

    // assign the value in the symbol table
    symList->val.c[0] = tok.token[0];

    // read the last semi colon
    retval &= parseSemi(f);
  } else if (tok.type == Osquare) {
    // else it is an open bracket signifying an array
    // reassign the token type to be a string
    symList->token.type = String;
      
    // parse the array length (don't do anything, though)
    retval &= parseArrayLen(f);

    // parse the equal sign
    retval &= parseEquals(f);

    // now parse the value
    retval &= getToken(f, &tok);

    // this should be a string
    if (tok.type != String) {
      logError("paramParser::parseChar");
      logPrintf("  Expected a string, got %s\n", tok.token);
      printParsePosition();
      return 0;
    }

    // assign the value in the symbol table
    strcpy(symList->val.c, tok.token);

    // read the last semi colon
    retval &= parseSemi(f);
  } else {
    logError("paramParser::parseChar");
    logPrintf("  Expected a = or [, got %s\n", tok.token);
    printParsePosition();
    return 0;
  }

  return retval;
}

/*****************************************************************************
 *  FUNCTION:           parseStatements
 *  DESCRIPTION: 	
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseStatements(FILE* in, parserToken *t) {
  int retval = 1;

  if (t->type == Symbol) {
    if (!strcmp(t->token, "enum")) {
      retval = parseEnum(in);
    } else if (!strcmp(t->token, "int")) {	
      retval = parseInt(in);
    } else if (!strcmp(t->token, "float")) {	
      retval = parseFloat(in);
    } else if (!strcmp(t->token, "double")) {	
      retval = parseDouble(in);
    } else if (!strcmp(t->token, "char")) {	
      retval = parseChar(in);
    } else {
      logPrintf("parseFile(): unknown token %s\n", t->token);
      return 0;
    }
  } else {
    logPrintf("parseFile(): expected token type Symbol, got %s\n", t->token);
    return 0;
  }	

  return retval;
}

/*****************************************************************************
 * PUBLIC FUNCTIONS
 *****************************************************************************/

paramParser::paramParser(void) {
  tableList = new ptrList(50);
  contextName = NULL;
  contextHead = NULL;
  symList = NULL;
}

paramParser::~paramParser(void) {
  freeSymbols();
  delete tableList;
}

void paramParser::freeSymbols(void) {
  for (int i = 0; i < tableList->n; i++) {
    parserSymbol *ctxHead = (parserSymbol *)(tableList->list[i]);
    parserSymbol *temp;

    for (; ctxHead; ctxHead = temp) {
      if (ctxHead) temp = ctxHead->next;
      delete ctxHead;
    }
  }

  parserContext *nextCtx;
  for (parserContext *ctx = contextName; ctx; ctx = nextCtx) {
    if (ctx) nextCtx = ctx->next;
    delete ctx;
  }

  contextName = NULL;  
  contextHead = NULL;
  symList = NULL;
  tableList->n = 0;
}

/*****************************************************************************
 *  FUNCTION:           parseFile
 *  DESCRIPTION: 	puts all variables and values in the symbol table
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::parseFile(const char *fileName) {
  FILE* in;
  parserToken tok;
  int retval = 1;

  freeSymbols();

  // open the file
  in = fopen(fileName, "r");

  if (in == NULL) {
    logPrintf("paramParser::parseFile(): Unable to open file %s\n", fileName);
    return 0;
  }

  // create a symbol list for the global context; add a new context
  // pointer to the list of contexts
  contextHead = new parserSymbol;
  globalContext = contextHead;
  contextHead->token.token[0] = 0;  // empty name for global context
  tableList->addPtr(contextHead);
  symList = NULL;

  while (1) {
    // parse the common information at the top of the file
    retval &= getToken(in, &tok);
      
    // check if end of file
    if (tok.type == End) {
      fclose(in);
      break;
    }

    // check if a hash mark marking the beginning of the next context
    if (tok.type == Hash) {
      // first, set the current context's symbol list to symList,
      // and the zero symList to start a new list
      contextHead->next = symList;
      symList = NULL;

      // read the context name
      if (!getToken(in, &tok)) {
	logPrintf("couldn't read context name\n");
	retval = 0;
	break;
      }

      // create a new contextHead and copy the context name into it
      contextHead = new parserSymbol;
      strncpy(contextHead->token.token, tok.token, 80);
      tableList->addPtr(contextHead);

      // get next token
      getToken(in, &tok);
    }

    // parse the statements based on the variable type
    if (!parseStatements(in, &tok)) {
      logPrintf("error parsing variables in context '%s'\n",
	     contextHead->token.token[0] ?
	     contextHead->token.token : "<global>");
      retval = 0;
    }
  }

  if (retval) {
    // everything's ok, so set the current context's symbol list
    contextHead->next = symList;
  } else {
    // errors reading file; set context, symList to NULL
    contextName = NULL;  
    contextHead = NULL;
    symList = NULL;
  }
  
  parseGlobals(this);

  return retval;
}

parserSymbol *paramParser::getSymbol(const char *name, int type) {
  parserSymbol *sym;

  for (sym = symList; 
       sym && (strcmp(name, sym->token.token) || sym->token.type != type); 
       sym = sym->next);

  if (!sym && contextHead != globalContext) {
    // also check the global context if we couldn't find the symbol
    // in the current context
    for (sym = globalContext->next; 
	 sym && (strcmp(name, sym->token.token) || sym->token.type != type); 
	 sym = sym->next);
  }
  return sym;
}
      
/*****************************************************************************
 *  FUNCTION:    	parserGetInt
 *  DESCRIPTION: 	returns a value of an integer variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getInt(const char *name, int &val, int quiet) {
  parserSymbol *sym = getSymbol(name, Integer);

  if (sym) {
    val = sym->val.i;
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getInt(): Unknown variable name %s\n", name);
    logPrintf("  default value: %d\n", val);
  }
  return 0;
}

/*****************************************************************************
 *  FUNCTION:    	parserGetFloat
 *  DESCRIPTION: 	returns the value of a float variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getFloat(const char *name, float &val, int quiet) {
  parserSymbol *sym = getSymbol(name, Floating);

  if (sym) {
    val = sym->val.d;
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getFloat(): Unknown variable name %s\n", name);
    logPrintf("  default value: %g\n", val);
  }
  return 0;
}

/*****************************************************************************
 *  FUNCTION:    	parserGetDouble
 *  DESCRIPTION: 	returns the value of a double variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getDouble(const char *name, double &val, int quiet) {
  parserSymbol *sym = getSymbol(name, Floating);

  if (sym) {
    val = sym->val.d;
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getDouble(): Unknown variable name %s\n", name);
    logPrintf("  default value: %g\n", val);
  }
  return 0;
}

/*****************************************************************************
 *  FUNCTION:    	parserGetChar
 *  DESCRIPTION: 	returns the value of a char variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getChar(const char *name, char &val, int quiet) {
  parserSymbol *sym = getSymbol(name, Char);

  if (sym) {
    val = sym->val.c[0];
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getChar(): Unknown variable name %s\n", name);
    logPrintf("  default value: %c\n", val);
  }
  return 0;
}

/*****************************************************************************
 *  FUNCTION:    	parserGetString
 *  DESCRIPTION: 	returns the value of a string variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getString(const char *name, const char *&val, int quiet) {
  parserSymbol *sym = getSymbol(name, String);

  if (sym) {
    val = sym->val.c;
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getString(): Unknown variable name %s\n", name);
    logPrintf("  default value: %s\n", val);
  }
  return 0;
}

/*****************************************************************************
 *  FUNCTION:    	parserGetEnum
 *  DESCRIPTION: 	returns the value of an enumerated variable
 *  INPUTS:      
 *  OUTPUTS:     
 *  EXCEPTIONS:  
 *  DESIGN:      
 *  NOTES:       
 *****************************************************************************/

int paramParser::getEnum(const char *name, int &val, int quiet) {
  parserSymbol *sym = getSymbol(name, Enum);

  if (sym) {
    val = sym->val.i;
    return 1;
  }

  if (!quiet) {
    logPrintf("paramParser::getEnum(): Unknown variable name %s\n", name);
    logPrintf("  default value: %d\n", val);
  }
  return 0;
}

int paramParser::getTriple(const char *name, triple &val, int quiet) {
  int retval = 1;

  sprintf(scratch, "%sX", name);
  retval &= getDouble(scratch, val(0), quiet);

  sprintf(scratch, "%sY", name);
  retval &= getDouble(scratch, val(1), quiet);

  sprintf(scratch, "%sZ", name);
  retval &= getDouble(scratch, val(2), quiet);

  return retval;
}
 
int paramParser::getQuaternion(const char *name, quaternion &val, int quiet) {
  int retval = 1;

  sprintf(scratch, "%sR", name);
  retval &= getDouble(scratch, val.r, quiet);

  sprintf(scratch, "%sI", name);
  retval &= getDouble(scratch, val.i, quiet);

  sprintf(scratch, "%sJ", name);
  retval &= getDouble(scratch, val.j, quiet);

  sprintf(scratch, "%sK", name);
  retval &= getDouble(scratch, val.k, quiet);

  if (abs(val) > 1e-6) {
    val /= abs(val);
  } else {
    val = 0;
  }

  return retval;
}

int paramParser::setContext(const char *ctxName) {
  for (int i = 0; i < tableList->n; i++) {
    parserSymbol *ctxHead = (parserSymbol *)(tableList->list[i]);

    if ((!ctxName && ctxHead->token.token[0] == 0) || // global context
	!strncmp(ctxHead->token.token, ctxName, 80)) {
      symList = ctxHead->next;
      if (!symList && ctxName) {
	logPrintf("warning in paramParser::setContext():\n");
	logPrintf("  no symbols for context %s\n", ctxName);
      }
      return 1;
    }
  }

  return 0;
}

int paramParser::pushContext(const char *ctxName) {
  if (!setContext(ctxName)) {
    logPrintf("paramParser::pushContext(): bad context %s\n", ctxName);
    return 0;
  }
  
  parserContext *newCtx = new parserContext;
  strncpy(newCtx->name, ctxName, 80);
  newCtx->next = contextName;
  contextName = newCtx;
  
  return 1;
}

int paramParser::popContext(void) {
  parserContext *oldCtx;

  if (!contextName) {
    logPrintf("paramParser::popContext(): no more contexts.\n");
    return 0;
  }

  oldCtx = contextName->next;
  delete contextName;
  contextName = oldCtx;
  
  if (contextName) {
    if (!setContext(contextName->name)) {
      logPrintf("paramParser::popContext(): bad context %s\n", 
		contextName->name);
      logPrintf("  (probably a result of an earlier error; check output)\n");
      return 0;
    }
  } else {
    setContext(NULL);
  }
  
  return 1;
}
