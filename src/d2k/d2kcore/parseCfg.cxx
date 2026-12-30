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
//   $Id: parseCfg.cxx,v 1.2 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: parseCfg.cxx,v $
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.14  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <configuration.h>
#include <components.h>
#include <parseCfg.h>
#include <synDB.h>

static const char *CONST_STR = "const";
static const char *COMMP_STR = "commp";
static const char *SUBP_STR = "subp";
static const char *VAR_STR = "var";
static const char *NIL = "nil";
static const char *LEFT = "left";
static const char *RIGHT = "right";
static const char *INHERIT = "inherit";
static const char *separators = " \n\t";
static const char *separatorsP = " \n\t()";
static char *target = NULL;
static int errorFlag = 0;
static int tokFlag;
static char buf[1000];
static int readingFromFile = 0;
static FILE *theFP;
static int lineNum = 0;

void resetCfgParser(void) { lineNum = 0; }

const char *constFlagToStr(constEnum f) {
  switch (f) {
    case VAR:
      return VAR_STR;
    case CONST:
      return CONST_STR;
    case COMMP:
      return COMMP_STR;
    case SUBP:
      return SUBP_STR;
  }

  return "BAD_FLAG";
}

void exitAfterError(void) {
  logPrintf("Found %d error(s)\n", errorFlag);
  exit(-1);
}

void resetTokenizer(char *string) {
  target = string;
  tokFlag = 1;
}

int compareToken(const char *string, const char *token) {
  if (!string && token || string && !token) return 1;
  return strncmp(string, token, strlen(token));
}

char *eatToken(const char *token) {
  target += strlen(token);
  while (*target && strchr(separators, target[0])) target++;
  return target;
}

char *getNextToken() {
  if (tokFlag) {
    tokFlag = 0;

    // eat initial whitespace
    while (*target && strchr(separators, target[0])) target++;
    // return first non-whitespace character
    if (*target) return target;
    return NULL;
  }

  // eat current token up to space or paren
  while (*target && !strchr(separatorsP, target[0])) target++;
  if (!target) return 0;

  // eat whitespace before next token
  while (*target && strchr(separators, target[0])) target++;

  if (*target)
    return target;
  else
    return NULL;
}

char *findNextTokenAfterParen(void) {
  target++;

  // if the next character was a separator, it will have been set
  // to null by strtok.  So, we should return the next token.
  if (strchr(separators, *target)) return getNextToken();

  // next character wasn't a separator, so return it.
  tokFlag = 0;
  return target;
}

int expectChar(char c, char *string) {
  if (!string || *string != c) {
    logPrintf("%s\n", string);
    logPrintf("Error: expected '%c' at line %d\n", c, lineNum);
    errorFlag++;
    return 0;
  }
  tokFlag = 0;
  return 1;
}

int readInt(char **str, int *i) {
  if (sscanf(*str, "%d", i) != 1) {
    logPrintf("Expected integer: %s at line %d\n", *str, lineNum);
    errorFlag++;
    return 0;
  }
  *str = getNextToken();
  return 1;
}

int readULong(char **str, unsigned long *i) {
  if (sscanf(*str, "%ld", i) != 1) {
    logPrintf("Expected unsigned long: %s at line %d\n", *str, lineNum);
    errorFlag++;
    return 0;
  }
  *str = getNextToken();
  return 1;
}

int readDouble(char **str, double *d) {
  if (sscanf(*str, "%lf", d) != 1) {
    logPrintf("Expected double: %s at line %d\n", *str, lineNum);
    errorFlag++;
    return 0;
  }
  *str = getNextToken();
  return 1;
}

int readConstFlag(char **string, constEnum *i) {
  if (!compareToken(*string, CONST_STR)) {
    *i = CONST;
  } else if (!compareToken(*string, VAR_STR)) {
    *i = VAR;
  } else if (!compareToken(*string, COMMP_STR)) {
    *i = COMMP;
  } else if (!compareToken(*string, SUBP_STR)) {
    *i = SUBP;
  } else {
    logPrintf("expected CONST | VAR | COMMP | SUBP: %s at line %d\n", *string,
              lineNum);
    errorFlag++;
    fflush(stderr);
    *i = VAR;
    return 0;
  }
  *string = getNextToken();
  return 1;
}

param *parseParameterString(char **string) {
  int retval;
  param *p = new param;
  resetTokenizer(*string);
  retval = expectChar('(', *string);

  if (retval) *string = findNextTokenAfterParen();

  if (retval) retval &= readConstFlag(string, &(p->constFlag));
  if (retval) retval &= readDouble(string, &(p->min));
  if (retval) retval &= readDouble(string, &(p->max));
  if (retval) retval &= readULong(string, &(p->bits));
  if (retval) retval &= readULong(string, &(p->ival));
  p->computeVal();
  p->componentName = NULL;

  if (retval) retval &= expectChar(')', *string);
  if (retval) *string = findNextTokenAfterParen();

  if (!retval) {
    logError("parseParameterString");
    logPrintf("  couldn't read parameter string.\n");
    return NULL;
  }

  return p;
}

attachment *parseAttachmentString(char **string) {
  int retval;
  attachment *att = new attachment;

  resetTokenizer(*string);
  *string = getNextToken();
  retval = *string ? 1 : 0;
  if (retval) retval &= expectChar('(', *string);
  if (retval) {
    *string = findNextTokenAfterParen();
    retval = *string ? 1 : 0;
  }

  if (retval) retval &= readConstFlag(string, &(att->constFlag));
  if (retval) retval &= readInt(string, &(att->connectorID));
  if (!retval) {
    logError("parseAttachnmentString");
    logPrintf("  couldn't read attachment.\n");
    return NULL;
  }
  if (!compareToken(*string, NIL)) {
    // no connection, or connection to a parent
    att->otherModuleRef = -1;
    att->otherConnectorID = -1;
    *string = getNextToken();
  } else {
    // read (part-ref  connector-id  LEFT|RIGHT|INHERIT twist-parameter)
    if (retval) retval &= expectChar('(', *string);
    *string = findNextTokenAfterParen();

    if (retval) retval &= readInt(string, &(att->otherModuleRef));
    if (retval) retval &= readInt(string, &(att->otherConnectorID));
    if (!retval) {
      logPrintf("parseAttachmentString() failed.\n");
      return NULL;
    } else if (!compareToken(*string, LEFT)) {
      att->whichSide = module::LEFT;
      *string = getNextToken();
    } else if (!compareToken(*string, RIGHT)) {
      att->whichSide = module::RIGHT;
      *string = getNextToken();
    } else if (!compareToken(*string, INHERIT)) {
      att->whichSide = module::INHERIT;
      *string = getNextToken();
    } else {
      logError("parseAttachnmentString");
      logPrintf("  Expected LEFT, RIGHT, or INHERIT token: %s at line %d\n",
                *string, lineNum);
      return NULL;
    }

    param *p = parseParameterString(string);
    if (p) {
      att->twist = *p;
      delete p;
    } else {
      logError("parseAttachnmentString");
      logPrintf("  couldn't read twist param\n");
      return NULL;
    }

    retval &= expectChar(')', *string);
    if (retval) *string = findNextTokenAfterParen();
  }

  if (retval)
    retval &= expectChar(')', *string);
  else {
    logError("parseAttachnmentString");
    logPrintf("  couldn't read attachment.\n");
    return NULL;
  }
  *string = findNextTokenAfterParen();

  return att;
}

module *parseModuleString(char **string, const componentDB *compDB) {
  module *m;
  char *temp;

  resetTokenizer(*string);
  *string = getNextToken();
  if (!*string) return NULL;  // empty line

  // first character should be an open paren
  if (!expectChar('(', *string)) {
    logError("parseModuleString");
    logPrintf("  couldn't read initial paren\n");
    return NULL;
  }

  // next should be the module name
  *string = findNextTokenAfterParen();

  // need to terminate the string after the module name
  temp = strchr(*string, ' ');
  if (temp) *temp = 0;

  m = createModuleByName(*string);

  // restore the string to its previous state
  if (temp) *temp = ' ';

  if (!m) {
    logError("parseModuleString");
    logPrintf("  unknown module class %s at line %d\n", *string, lineNum);
    errorFlag++;
    return NULL;
  }

  *string = getNextToken();

  if (m->requiresContext()) {
    if (compDB) {
      // must read componentContext next

      // need to terminate the string after the module name
      temp = strchr(*string, ' ');
      if (temp) *temp = 0;
      m->context = compDB->getContextByName(*string);
      // restore the string to its previous state
      if (temp) *temp = ' ';

      if (!m->context) {
        logError("parseModuleString");
        logPrintf("  couldn't find componentContext %s for %s\n", *string,
                  m->className());
        errorFlag++;
        return NULL;
      }
      *string = getNextToken();
    } else {
      logError("parseModuleString");
      logPrintf("  component context required for module %s\n", m->className());
      errorFlag++;
      return NULL;
    }
  } else {
    m->context = NULL;
  }

  if (!compareToken(*string, NIL)) {
    // no parameters
    if (m->numParams() != 0) {
      logError("parseModuleString");
      logPrintf("  expected %d parameters at line %d\n", m->numParams(),
                lineNum);
      delete m;
      errorFlag++;
      return NULL;
    }
    *string = getNextToken();
  } else {
    // next should be an open paren, starting the list of parameters

    if (!expectChar('(', *string)) {
      logError("parseModuleString");
      logPrintf("  couldn't read opening paren for parameter list.\n");
      return NULL;
    }
    *string = findNextTokenAfterParen();

    // next should be a series of parameters, each of which is enclosed
    // in parens
    while (**string != ')') {
      param *p = parseParameterString(string);
      if (!p) {
        logError("parseModuleString");
        logPrintf("  couldn't read parameter %d.\n", isize(m->params));
        return NULL;
      }
      m->params.emplace_back(p);
      if (readingFromFile && !*string) {
        if (fgets(buf, 1000, theFP)) {
          lineNum++;
          *string = buf;
          resetTokenizer(*string);
          *string = getNextToken();
        } else {
          logError("parseModuleString");
          logPrintf("  unexpected EOF at line %d.\n", lineNum);
          return NULL;
        }
      }
    }
    // there should be exactly the right number of params
    if (isize(m->params) != m->numParams()) {
      logError("parseModuleString");
      logPrintf(
          "  Wrong number of params for module %s (%d should be %d)\n"
          "  at line %d\n",
          m->className(), isize(m->params), m->numParams(), lineNum);
      errorFlag++;
      return NULL;
    }
    *string = findNextTokenAfterParen();
  }

  if (readingFromFile && !*string) {
    if (fgets(buf, 1000, theFP)) {
      lineNum++;
      *string = buf;
      resetTokenizer(*string);
      *string = getNextToken();
    } else {
      logError("parseModuleString");
      logPrintf("  unexpected EOF at line %d.\n", lineNum);
      exit(-1);
    }
  }

  if (!compareToken(*string, NIL)) {
    // no attachments
    *string = getNextToken();
  } else {
    // next should be an open paren starting the list of attachments
    if (!expectChar('(', *string)) {
      logError("parseModuleString");
      logPrintf("  couldn't read open paren for attachment list\n");
      return NULL;
    }

    *string = findNextTokenAfterParen();
    while (**string != ')') {
      attachment *att = parseAttachmentString(string);
      if (!att) {
        logError("parseModuleString");
        logPrintf("  couldn't read attachment %d\n", isize(m->attachments));
        return NULL;
      }
      m->attachments.emplace_back(att);
      if (readingFromFile && !*string) {
        if (fgets(buf, 1000, theFP)) {
          lineNum++;
          *string = buf;
          resetTokenizer(*string);
          *string = getNextToken();
        } else {
          logError("parseModuleString");
          logPrintf("  unexpected EOF at line %d.\n", lineNum);
          return NULL;
        }
      }
    }
    // eat parent closing list of attachments
    *string = findNextTokenAfterParen();
  }

  if (readingFromFile && !*string) {
    if (fgets(buf, 1000, theFP)) {
      lineNum++;
      *string = buf;
      resetTokenizer(*string);
      *string = getNextToken();
    } else {
      logError("parseModuleString");
      logPrintf("  unexpected EOF at line %d.\n", lineNum);
      exit(-1);
    }
  }
  *string = findNextTokenAfterParen();

  return m;
}

configuration *parseConfigurationStrings(char **strings,
                                         const componentDB *compDB) {
  configuration *cfg = new configuration;

  readingFromFile = 0;

  lineNum = 0;
  for (int i = 0; strings[i] && strings[i][0]; i++) {
    lineNum++;
    module *proto = parseModuleString(&(strings[i]), compDB);
    if (!proto) {
      logError("parseConfigurationString");
      logPrintf("  parseModuleString() failed reading module %d.\n",
                isize(cfg->prototypes));
      delete cfg;
      return 0;
    }
    proto->cfg = cfg;
    cfg->prototypes.emplace_back(proto);
    proto->ref = isize(cfg->prototypes) - 1;

    // fix up module's attachments' refs
    for (int j = 0; j < proto->numAttachments(); j++) {
      proto->getAttachment(j)->moduleRef = proto->ref;
    }
  }
  if (errorFlag) {
    logError("parseConfigurationString");
    logPrintf("  found %d errors.\n", errorFlag);
    return NULL;
  }

  return cfg;
}

configuration *parseConfigurationString(char *buf, const componentDB *compDB,
                                        int numModules, int numTaskParams) {
  configuration *cfg = new configuration;
  char *string = buf + 1;  // eat initial paren

  readingFromFile = 0;

  lineNum = 0;
  int i;
  for (i = 0; i < numModules; i++) {
    module *proto = parseModuleString(&string, compDB);
    if (!proto) {
      logError("parseConfigurationStrings");
      logPrintf("  parseModuleString() failed for module %d.\n", i);
      delete cfg;
      return 0;
    }
    proto->cfg = cfg;
    cfg->prototypes.emplace_back(proto);
    proto->ref = isize(cfg->prototypes) - 1;

    // fix up module's attachments' refs
    for (int j = 0; j < proto->numAttachments(); j++) {
      proto->getAttachment(j)->moduleRef = proto->ref;
    }
  }

  if (errorFlag) {
    logError("parseConfigurationStrings");
    logPrintf("  found %d errors.\n", errorFlag);
    return NULL;
  }
  if (numTaskParams > 0) {
    cfg->taskParams = std::make_unique<std::vector<std::unique_ptr<param>>>();
  }

  string += 2;  // eat closing paren, newline

  for (i = 0; i < numTaskParams; i++) {
    param *p = parseParameterString(&string);
    if (p) {
      cfg->taskParams->emplace_back(p);
    } else {
      logError("parseConfigurationStrings");
      logPrintf("  failed to read task parameter %d\n", i);
      delete cfg;
      return NULL;
    }
  }

  return cfg;
}

std::unique_ptr<std::vector<std::unique_ptr<param>>> readParameterList(FILE *fp,
                                                                       int np) {
  int i, j;
  char *s;
  std::unique_ptr<std::vector<std::unique_ptr<param>>> l;

  readingFromFile = 1;
  theFP = fp;

  for (i = 0; i < np && fgets(buf, 1000, theFP); i++) {
    s = buf;
    lineNum++;

    param *p = parseParameterString(&s);
    if (p) {
      if (!l) l = std::make_unique<std::vector<std::unique_ptr<param>>>();
      l->emplace_back(p);
    } else {
      logError("readParameterList(FILE, int)");
      logPrintf("  failed to read parameter at line %d\n", lineNum);
      break;
    }
  }

  if (i != np) {
    logError("readParameterList(FILE, int)");
    logPrintf("  could only read %d params (need %d) at line %d\n", i, np,
              lineNum);
    return NULL;
  }

  return l;
}

std::unique_ptr<std::vector<std::unique_ptr<param>>> readParameterList(
    char **strings, int np) {
  int i, j;
  std::unique_ptr<std::vector<std::unique_ptr<param>>> l;

  readingFromFile = 0;

  lineNum = 0;

  for (i = 0; i < np && strings[i] && strings[i][0]; i++) {
    param *p = parseParameterString(&(strings[i]));
    lineNum++;
    if (p) {
      if (!l) l = std::make_unique<std::vector<std::unique_ptr<param>>>();
      l->emplace_back(p);
    } else {
      logError("readParameterList(char **, int)");
      logPrintf("  failed to read parameter at line %d\n", lineNum);
      break;
    }
  }

  if (i != np) {
    logError("readParameterList(char **, int)");
    logPrintf("  could only read %d params (need %d) at line %d\n", i, np,
              lineNum);
    return NULL;
  }

  return l;
}

std::unique_ptr<std::vector<std::unique_ptr<module>>> readModuleList(
    FILE *fp, const componentDB *compDB) {
  char *s;
  auto p = std::make_unique<std::vector<std::unique_ptr<module>>>();

  readingFromFile = 1;
  theFP = fp;

  while (fgets(buf, 1000, theFP)) {
    lineNum++;
    s = buf;

    module *m = parseModuleString(&s, compDB);
    if (m)
      p->emplace_back(m);
    else {
      logError("readModuleList");
      logPrintf("  error reading module %d\n", isize(*p));
    }
  }
  if (errorFlag) {
    logError("readModuleList");
    logPrintf("  found %d errors.\n", errorFlag);
    return NULL;
  }

  return p;
}

std::unique_ptr<configuration> readConfigurationFile(
    FILE *fp, const componentDB *compDB) {
  std::unique_ptr<configuration> cfg;
  char *s;

  if (!fp) {
    logError("readConfigurationFile");
    logPrintf("  null file pointer; couldn't open file.\n");
    return NULL;
  }

  readingFromFile = 1;

  theFP = fp;

  while (fgets(buf, 1000, theFP)) {
    lineNum++;
    s = buf;

    // eat initial paren
    while (*s && strchr(separators, *s)) s++;
    if (*s == '(' && !cfg) {
      // need to read opening paren for cfg
      s++;
      cfg = std::make_unique<configuration>();
    } else if (!*s)
      continue;

    if (*s == ')') break;  // read closing paren of cfg
    module *proto = parseModuleString(&s, compDB);
    if (!proto) {
      logError("readConfigurationFile");
      logPrintf("  parseModuleString() failed for module %d.\n",
                isize(cfg->prototypes));
      return NULL;
    }

    proto->cfg = cfg.get();
    cfg->prototypes.emplace_back(proto);
    proto->ref = isize(cfg->prototypes) - 1;

    // fix up module's attachments' refs
    for (int j = 0; j < proto->numAttachments(); j++) {
      proto->getAttachment(j)->moduleRef = proto->ref;
    }

    if (s && *s == ')') break;  // read closing paren of cfg
  }
  if (errorFlag) {
    logError("readConfigurationFile");
    logPrintf("Found %d errors.\n", errorFlag);
    return NULL;
  }

  return cfg;
}

void writeParameter(param *p, FILE *fp) {
  fprintf(fp, "(%s %g %g %lu %lu)", constFlagToStr(p->constFlag), p->min,
          p->max, p->bits, p->ival);
}

void writeAttachment(attachment *att, FILE *fp) {
  fprintf(fp, "(%s %d ", constFlagToStr(att->constFlag), att->connectorID);
  if (att->otherModuleRef < 0) {
    fprintf(fp, "NIL)\n");
  } else {
    fprintf(fp, "(%d %d %s ", att->otherModuleRef, att->otherConnectorID,
            att->whichSide == module::LEFT
                ? LEFT
                : (att->whichSide == module::RIGHT ? RIGHT : INHERIT));
    writeParameter(&att->twist, fp);
    fprintf(fp, "))");
  }
}

void writeModule(module *m, FILE *fp) {
  int i;

  if (!m) {
    fprintf(fp, "nil");
    return;
  }

  if (m->requiresContext()) {
    fprintf(fp, "(%s %s (", m->className(),
            m->context ? m->context->ctxName : "nil");
  } else {
    fprintf(fp, "(%s (", m->className());
  }

  for (i = 0; i < isize(m->params); i++) {
    writeParameter(m->getParam(i), fp);
    if (i < isize(m->params) - 1) fprintf(fp, "\n");
  }

  fprintf(fp, ")\n (");
  for (i = 0; i < isize(m->attachments); i++) {
    writeAttachment(m->getAttachment(i), fp);
    if (i < isize(m->attachments) - 1) fprintf(fp, "\n");
  }
  fprintf(fp, "))");
}

void writeCfg(configuration *cfg, FILE *fp) {
  int i;

  fprintf(fp, "(");
  for (i = 0; i < cfg->numPrototypes(); i++) {
    writeModule(cfg->getPrototype(i), fp);
    if (i < cfg->numPrototypes() - 1) fprintf(fp, "\n");
  }
  fprintf(fp, ")\n");
  for (i = 0; i < cfg->numTaskParams(); i++) {
    writeParameter(cfg->getTaskParam(i), fp);
    fprintf(fp, "\n");
  }
}

int writeCfg(configuration *cfg, const char *filename) {
  int i;
  FILE *fp = fopen(filename, "w");
  if (!fp) {
    logPrintf("error in writeCfg(): couldn't open file %s for output.\n",
              filename);
    return 0;
  }

  fprintf(fp, "(");
  for (i = 0; i < cfg->numPrototypes(); i++) {
    writeModule(cfg->getPrototype(i), fp);
    if (i < cfg->numPrototypes() - 1) fprintf(fp, "\n");
  }
  fprintf(fp, ")\n");
  for (i = 0; i < cfg->numTaskParams(); i++) {
    writeParameter(cfg->getTaskParam(i), fp);
    fprintf(fp, "\n");
  }
  fclose(fp);

  return 1;
}

void storeParameter(param *p, char **str) {
  sprintf(*str, "(%s %g %g %lu %lu)", constFlagToStr(p->constFlag), p->min,
          p->max, p->bits, p->ival);
  *str += strlen(*str);
}

void storeAttachment(attachment *att, char **str) {
  sprintf(*str, "(%s %d ", constFlagToStr(att->constFlag), att->connectorID);
  *str += strlen(*str);
  if (att->otherModuleRef < 0) {
    sprintf(*str, "NIL)\n");
    *str += strlen(*str);
  } else {
    sprintf(*str, "(%d %d %s ", att->otherModuleRef, att->otherConnectorID,
            att->whichSide == module::LEFT
                ? LEFT
                : (att->whichSide == module::RIGHT ? RIGHT : INHERIT));
    *str += strlen(*str);
    storeParameter(&att->twist, str);
    sprintf(*str, "))");
    *str += strlen(*str);
  }
}

void storeModule(module *m, char **str) {
  int i;

  if (!m) {
    sprintf(*str, "nil");
    *str += strlen(*str);
    return;
  }

  if (m->requiresContext()) {
    sprintf(*str, "(%s %s (", m->className(),
            m->context ? m->context->ctxName : "nil");
    *str += strlen(*str);
  } else {
    sprintf(*str, "(%s (", m->className());
    *str += strlen(*str);
  }

  for (i = 0; i < isize(m->params); i++) {
    storeParameter(m->getParam(i), str);
    if (i < isize(m->params) - 1) {
      sprintf(*str, " ");
      *str += strlen(*str);
    }
  }

  sprintf(*str, ") (");
  *str += strlen(*str);
  for (i = 0; i < isize(m->attachments); i++) {
    storeAttachment(m->getAttachment(i), str);
    if (i < isize(m->attachments) - 1) {
      sprintf(*str, " ");
      *str += strlen(*str);
    }
  }
  sprintf(*str, "))");
  *str += strlen(*str);
}

void storeCfg(configuration *cfg, char *buf) {
  int i;
  char *str;

  str = buf;
  str[0] = '(';
  str++;
  for (i = 0; i < cfg->numPrototypes(); i++) {
    storeModule(cfg->getPrototype(i), &str);
    str[0] = '\n';  // replace terminator w/ newline
    str++;
  }
  str[-1] = ')';  // replace newline w/ close paren
  str[0] = '\n';
  str++;

  for (i = 0; i < cfg->numTaskParams(); i++) {
    storeParameter(cfg->getTaskParam(i), &str);
    str[0] = '\n';  // replace terminator w/ newline
    str++;
  }
}
