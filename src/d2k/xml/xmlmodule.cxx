//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
//
// This file was written for use with Darwin2K.
//  Copyright (C) 2001 Christopher H. Lee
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
//   $Id: xmlmodule.cxx,v 1.6 2002/05/21 22:01:40 underdog Exp $
//
// Change history:
//   $Log: xmlmodule.cxx,v $
//   Revision 1.6  2002/05/21 22:01:40  underdog
//   updated for libxml2 compatibility
//
//   Revision 1.5  2002/01/30 03:22:06  underdog
//   updated to get compiling to work after code reorganization
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <glib.h>
#include <libxml/tree.h>
#include <libxml/parser.h>

#define D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#include <dynoUser.h>
#include <dynoAux.h>

#include <paramParser.h>
#include <darwin2k.h>

#include "xmlmodule.h"

/* TODO:
 *  - Load Database elements from XML
 *  - Generate namespaces and reference to DTD when saving
 *  - Validation with DTD upon loading XML
 *    (this can eliminate some logErrors -- replace with g_assert's)
 */
typedef enum { RET_ERROR = -1, RET_FAILED = 0, RET_OK = 1 } Ret_t;

typedef enum { IS_OPTIONAL, IS_REQUIRED } ReqOpt_t;

static Ret_t xml_get_int_property(int *iret, xmlNodePtr node, char *name,
                                  ReqOpt_t reqopt) {
  static char *fn = "xml_get_int_property";
  xmlChar *prop = xmlGetProp(node, (xmlChar *)name);
  if (!prop) {
    if (IS_OPTIONAL == reqopt) {
      return RET_FAILED;
    } else {
      logError(fn);
      logPrintf("  missing required integer property '%s'\n", name);
      return RET_ERROR;
    }
  }
  *iret = atoi((char *)prop);
  g_free(prop);
  return RET_OK;
}

static Ret_t xml_get_luint_property(long unsigned int *iret, xmlNodePtr node,
                                    char *name, ReqOpt_t reqopt) {
  static char *fn = "xml_get_int_property";
  xmlChar *prop = xmlGetProp(node, (xmlChar *)name);
  long l;

  if (!prop) {
    if (IS_OPTIONAL == reqopt) {
      return RET_FAILED;
    } else {
      logError(fn);
      logPrintf("  missing required integer property '%s'\n", name);
      return RET_ERROR;
    }
  }
  l = atoi((char *)prop);
  if (l < 0) {
    logError(fn);
    logPrintf("  property '%s' must be positive (%s)\n", name, (char *)prop);
    return RET_ERROR;
  }
  g_free(prop);
  *iret = l;
  return RET_OK;
}

static Ret_t xml_get_double_property(double *dval, xmlNodePtr node, char *name,
                                     ReqOpt_t reqopt) {
  static char *fn = "xml_get_double_property";
  char *endptr;
  xmlChar *prop = xmlGetProp(node, (xmlChar *)name);
  if (!prop) {
    if (IS_OPTIONAL == reqopt) {
      return RET_FAILED;
    } else {
      logError(fn);
      logPrintf("  missing required real-number property '%s'\n", name);
      return RET_ERROR;
    }
  }
  *dval = (double)g_strtod((char *)prop, &endptr);
  if ((xmlChar *)endptr == prop) {
    logError(fn);
    logPrintf("  Expected double for property '%s' but got '%s'\n", name, prop);
    return RET_ERROR;
  }
  g_free(prop);
  return RET_OK;
}

static Ret_t xml_get_string_property(char **aret, xmlNodePtr node, char *name,
                                     ReqOpt_t reqopt) {
  static char *fn = "xml_get_string_property";
  g_assert(aret);
  *aret = (char *)xmlGetProp(node, (xmlChar *)name);
  if (!*aret) {
    if (IS_OPTIONAL == reqopt) {
      return RET_FAILED;
    } else {
      logError(fn);
      logPrintf("  missing required string property '%s'\n", name);
      return RET_ERROR;
    }
  }
  return RET_OK;
}

typedef struct {
  char *name;
  int val;
} XMLFlag_st;

static Ret_t xml_get_flag(int *iret, const XMLFlag_st *flags, xmlNodePtr node,
                          const char *name, ReqOpt_t optreq) {
  static char *fn = "xml_get_flag";
  g_assert(name);
  xmlChar *var_const = xmlGetProp(node, (xmlChar *)name);

  if (!var_const) {
    if (IS_OPTIONAL == optreq) {
      return RET_FAILED;
    } else {
      logError(fn);
      logPrintf("  Missing requied flag property '%s'\n", name);
      return RET_ERROR;
    }
  }

  g_assert(flags);
  for (int i = 0; flags[i].name; i++) {
    if (!strcmp((char *)var_const, flags[i].name)) {
      *iret = flags[i].val;
      g_free(var_const);
      return RET_OK;
    }
  }
  logError(fn);
  logPrintf("  Flag '%s' = '%s' is not one of (");
  for (int i = 0; flags[i].name; i++) {
    if (flags[i + 1].name) {
      logPrintf("%s|", flags[i].name);
    } else {
      logPrintf("%s", flags[i].name);
    }
  }
  logPrintf(")\n");
  g_free(var_const);
  return RET_ERROR;
}

static Ret_t xml_get_const_flag(constEnum *ceret, xmlNodePtr node) {
  static XMLFlag_st flags[] = {{"VAR", (int)VAR},
                               {"CONST", (int)CONST},
                               {"COMMP", (int)COMMP},
                               {"SUBP", (int)SUBP},
                               {NULL, 0}};
  return xml_get_flag((int *)ceret, flags, node, "type", IS_REQUIRED);
}

static param *xmlnode_to_module_parameter(xmlDocPtr doc, xmlNodePtr node,
                                          param *oldp) {
  static char *fn = "xmlnode_to_module_parameter";
  param *p = (oldp ? oldp : new param);
  double val;

  if (!node) {
    logError(fn);
    logPrintf("  NULL pointer passed as node\n");
    return NULL;
  }
  p->componentName = NULL;
  if (!strcmp((char *)node->name, "name-param")) {
    if (RET_OK != xml_get_string_property(&p->componentName, node, "component",
                                          IS_REQUIRED)) {
      if (!oldp) {
        delete p;
      }
      return NULL;
    }
    p->constFlag = CONST;
    p->min = 0;
    p->max = 0;
    p->bits = 1;
    p->ival = 0;
  } else if (!strcmp((char *)node->name, "const-param")) {
    if (RET_OK != xml_get_double_property(&val, node, "value", IS_REQUIRED)) {
      if (!oldp) {
        delete p;
      }
      return NULL;
    }
    p->constFlag = CONST;
    p->min = val;
    p->max = val;
    p->bits = 1;
    p->ival = 0;
  } else if (!strcmp((char *)node->name, "param")) {
    if (RET_OK != xml_get_const_flag(&p->constFlag, node) ||
        RET_OK != xml_get_double_property(&p->min, node, "min", IS_REQUIRED) ||
        RET_OK != xml_get_double_property(&p->max, node, "max", IS_REQUIRED) ||
        RET_OK != xml_get_luint_property(&p->bits, node, "bits", IS_REQUIRED) ||
        RET_OK != xml_get_luint_property(&p->ival, node, "ival", IS_REQUIRED)) {
      char *name = (char *)xmlGetProp(node, (xmlChar *)"name");
      if (name) {
        logPrintf("  Read of param '%s' failed\n", name);
        g_free(name);
      }
      return NULL;
    }
  } else {
    logError(fn);
    logPrintf(
        "  Expected (param|const-param|var-param)' "
        "but got '%s' element\n",
        node->name);
    return NULL;
  }

  p->computeVal();
  return p;
}

static Ret_t xmlnode_update_module_parameter(xmlDocPtr doc, xmlNodePtr node,
                                             GData **paramlist) {
  static char *fn = "xmlnode_update_module_parameter";
  char *name;
  param *p;
  if (RET_OK != xml_get_string_property(&name, node, "name", IS_REQUIRED)) {
    return RET_ERROR;
  }
  p = (param *)g_datalist_id_get_data(paramlist,
                                      g_quark_try_string((gchar *)name));
  if (!p) {
    logError(fn);
    logPrintf("  No parameter named '%s' in module\n", name);
    g_free(name);
    return RET_ERROR;
  }
  g_free(name);
  return (xmlnode_to_module_parameter(doc, node, p) ? RET_OK : RET_ERROR);
}

static Ret_t find_module_and_connector(int *modref, int *attachref,
                                       configuration *cfg, gchar *conn_spec) {
  static char *fn = "find_module_and_connector";
  gchar **splitspec = g_strsplit(conn_spec, "::", 2);
  connectorSpec *connspec;
  int i;

  if (!splitspec || !splitspec[0] || !splitspec[1]) {
    logError(fn);
    logPrintf("  attachment: expected '<module>::<connector>' but got '%s'",
              conn_spec);
    g_strfreev(splitspec);
    return RET_ERROR;
  }

  i = 0;
  while (i < cfg->numPrototypes() &&
         strcmp(cfg->getPrototype(i)->name, splitspec[0])) {
    i += 1;
  }
  if (i == cfg->numPrototypes()) {
    logError(fn);
    logPrintf("  attachment: no module named '%s' in configuration",
              splitspec[0]);
    g_strfreev(splitspec);
    return RET_ERROR;
  }

  *modref = i;

  i = 0;
  connspec = cfg->getPrototype(*modref)->getConnectorSpec();

  if (connspec) {
    i = 0;
    while (connspec[i].name && strcmp(connspec[i].name, splitspec[1])) {
      i += 1;
    }
    if (!connspec[i].name) {
      logError(fn);
      logPrintf("  attachment: no connector '%s' for module '%s'", splitspec[1],
                splitspec[0]);
      g_strfreev(splitspec);
      return RET_ERROR;
    }
    *attachref = i;
  } else {
    gchar *endptr;
    *attachref = strtol(splitspec[1], &endptr, 10);
    if (!endptr) {
      logError(fn);
      logPrintf(
          "  attachment: need integer attachment spec for module '%s', "
          "but got '%s'",
          splitspec[0], splitspec[1]);
      g_strfreev(splitspec);
      return RET_ERROR;
    }
    if (*attachref < 0 ||
        *attachref >= cfg->getPrototype(*modref)->numConnectors()) {
      logError(fn);
      logPrintf(
          "attachment: integer attachment number for module '%s' "
          " must be between 0 and %d (was %d)",
          splitspec[0], cfg->getPrototype(*modref)->numConnectors(),
          *attachref);
      g_strfreev(splitspec);
      return RET_ERROR;
    }
  }

  g_strfreev(splitspec);
  return RET_OK;
}

static Ret_t xmlnode_to_attachment(configuration *cfg, xmlNodePtr node) {
  static char *fn = "xmlnode_to_attachment";
  static XMLFlag_st which_side_flags[] = {{"left", (int)module::LEFT},
                                          {"right", (int)module::RIGHT},
                                          {"inherit", (int)module::INHERIT},
                                          {NULL, 0}};
  attachment *att;
  gchar *from_connection, *to_connection;
  module *from_module;

  if (!node) {
    logError(fn);
    logPrintf("  \n");
    return RET_ERROR;
  }
  if (strcmp((char *)node->name, "attachment")) {
    logError(fn);
    logPrintf("  Expected 'attachment' node but got '%s'\n", node->name);
    return RET_ERROR;
  }

  att = new attachment;
  g_assert(att);
  if (RET_OK != xml_get_const_flag(&att->constFlag, node) ||
      RET_OK != xml_get_flag((int *)&att->whichSide, which_side_flags, node,
                             "whichSide", IS_REQUIRED)) {
    delete att;
    return RET_ERROR;
  }

  if (!node->xmlChildrenNode) {
    logError(fn);
    logPrintf("  Attachment node lacks twist parameter\n");
    delete att;
    return RET_ERROR;
  } else {
    param *p =
        xmlnode_to_module_parameter(node->doc, node->xmlChildrenNode, NULL);
    if (!p) {
      delete att;
      return RET_ERROR;
    }
    att->twist = *p;
    delete p;
  }

  if (RET_OK != xml_get_string_property(&from_connection, node, "from",
                                        IS_REQUIRED) ||
      RET_OK !=
          xml_get_string_property(&to_connection, node, "to", IS_REQUIRED) ||
      RET_OK != find_module_and_connector(&att->moduleRef, &att->connectorID,
                                          cfg, from_connection) ||
      RET_OK != find_module_and_connector(&att->otherModuleRef,
                                          &att->otherConnectorID, cfg,
                                          to_connection)) {
    delete att;
    return RET_ERROR;
  }

  if (att->moduleRef >= att->otherModuleRef) {
    logError(fn);
    logPrintf(
        "  attachment: connecting module later in cfg to "
        "earlier module (%d >= %d)\n"
        "  from: '%s', to: '%s'\n",
        att->moduleRef, att->otherModuleRef, from_connection, to_connection);
    delete att;
    return RET_ERROR;
  }

  from_module = cfg->getPrototype(att->moduleRef);
  g_assert(from_module && from_module->attachments);

  from_module->attachments->addPtr(att);
  return RET_OK;
}

static module *xmlnode_to_module(xmlNodePtr node, const componentDB *compDB,
                                 int refnum) {
  static char *fn = "xmlnode_to_module";
  module *m;

  g_assert(!strcmp((char *)node->name, "module"));

  {
    char *tname;
    if (RET_OK != xml_get_string_property(&tname, node, "type", IS_REQUIRED)) {
      return NULL;
    }
    m = createModuleByName((char *)tname);
    g_assert(m);

    switch (xml_get_string_property(&m->name, node, "name", IS_OPTIONAL)) {
      case RET_OK:
        break;
      case RET_FAILED:
        m->name = g_strdup_printf("%s-%d", tname, refnum);
        break;
      case RET_ERROR:
        g_free(tname);
        delete m;
        return NULL;
    }
    g_free(tname);
  }

  if (!m->requiresContext()) {
    m->context = NULL;
  } else {
    if (!compDB) {
      g_error("component database required for module %s", m->className());
    }
    char *contextname;
    if (RET_OK !=
        xml_get_string_property(&contextname, node, "context", IS_REQUIRED)) {
      logError(fn);
      logPrintf("  component context required for %s modules\n",
                m->className());
      delete m;
      return NULL;
    }
    m->context = compDB->getContextByName(contextname);
    if (!m->context) {
      delete m;
      return NULL;
    }
  }

  if (node->xmlChildrenNode) {
    node = node->xmlChildrenNode;

    if (strcmp((char *)node->name, "parameters")) {
      logError(fn);
      logPrintf("  Expected 'parameters' node, got '%s'\n", node->name);
      delete m;
      return NULL;
    }

    int namemode = 0;
    if (RET_ERROR ==
        xml_get_int_property(&namemode, node, "usenames", IS_OPTIONAL)) {
      logError(fn);
      logPrintf("  Expected 'parameters' node, got '%s'\n", node->name);
      delete m;
    }

    if (namemode) {
      paramSpec *paramspec = m->getParamSpec();
      GData *paramlist;

      if (!paramspec) {
        logError(fn);
        logPrintf(
            "  usenames indicated, but no paramspec "
            "for module class '%s'",
            m->className());
        delete m;
        return NULL;
      }

      g_datalist_init(&paramlist);

      /* create set of default values */
      for (int i = 0; i < m->numParams(); i++) {
        param *p = new param;
        g_assert(paramspec[i].name);
        p->constFlag = CONST;
        p->min = p->max = paramspec[i].default_val;
        p->bits = 1;
        p->ival = 0;
        g_datalist_id_set_data(&paramlist,
                               g_quark_from_string(paramspec[i].name), p);
      }
      /* read user values to override defaults */
      for (xmlNodePtr paramnode = node->xmlChildrenNode; paramnode;
           paramnode = paramnode->next) {
        if (RET_ERROR ==
            xmlnode_update_module_parameter(node->doc, paramnode, &paramlist)) {
          g_datalist_clear(&paramlist);
          delete m;
          return NULL;
        }
      }
      /* make parameter list */
      for (int i = 0; i < m->numParams(); i++) {
        param *p = (param *)g_datalist_id_get_data(
            &paramlist, g_quark_from_string(paramspec[i].name));
        g_assert(p);
        p->computeVal();
        m->params->addPtr(p);
      }
      g_datalist_clear(&paramlist);
    } else {
      /* Using parameter order instead of parameter names */
      for (xmlNodePtr paramnode = node->xmlChildrenNode; paramnode;
           paramnode = paramnode->next) {
        param *p = xmlnode_to_module_parameter(node->doc, paramnode, NULL);
        if (!p) {
          delete m;
          return NULL;
        }
        m->params->addPtr(p);
      }
    }
    node = node->next;
  }
  if (m->params->n != m->numParams()) {
    logError(fn);
    logPrintf("  Wrong number of params for module %s (%d should be %d)\n",
              m->className(), m->params->n, m->numParams());
    delete m;
    return NULL;
  }

  /*g_assert (!node);*/
  return m;
}

/*
 * <configuration>
 *   <modules>
 *     <module name="(name)" type="(type)">
 *       <param>...</param>
 *     </module>
 *     ...
 *   </modules>
 *   <attachments>
 *     <attachment from="(name)::(connector)" to="(name)::(connector)">
 *       <param name="twist"> ... </param>
 *     </attachment>
 *     ...
 *   </attachments>
 * </configuration>
 */

configuration *d2kReadXMLConfigFile(const char *filename,
                                    const componentDB *c_db) {
  static char *fn = "d2kReadXMLConfigFile";

  xmlKeepBlanksDefault(0);

  configuration *cfg = new configuration;
  xmlDocPtr doc = xmlParseFile(filename);
  xmlNodePtr node, mnode, anode;
  int i;

  if (!doc) {
    logError(fn);
    logPrintf("  failed to read '%s'\n", filename);
    return NULL;
  }
  node = xmlDocGetRootElement(doc);

  if (!node || g_strcasecmp("d2k-robot-configuration", (char *)node->name) ||
      !node->xmlChildrenNode ||
      g_strcasecmp("modules", (char *)node->xmlChildrenNode->name) ||
      !node->xmlChildrenNode->next ||
      g_strcasecmp("attachments", (char *)node->xmlChildrenNode->next->name)) {
    logError(fn);
    logPrintf("  '%s' has invalid file format\n", filename);
    xmlFreeDoc(doc);
    return NULL;
  }

  node = node->xmlChildrenNode;

  /* Read modules */
  for (i = 0, mnode = node->xmlChildrenNode; mnode;
       i += 1, mnode = mnode->next) {
    module *proto = xmlnode_to_module(mnode, c_db, i);
    if (!proto) {
      logError(fn);
      logPrintf("  Module read failed -- aborting configuration parsing\n");
      delete cfg;
      xmlFreeDoc(doc);
      return NULL;
    }
    proto->cfg = cfg;
    cfg->prototypes->addPtr(proto);
    proto->ref = i;
  }

  node = node->next;
  /* These should have been detected with error reporting above */
  g_assert(node);
  g_assert(!g_strcasecmp("attachments", (char *)node->name));

  /* Read attachments */
  for (i = 0, anode = node->xmlChildrenNode; anode;
       i += 1, anode = anode->next) {
    if (RET_OK != xmlnode_to_attachment(cfg, anode)) {
      logError(fn);
      logPrintf("  Attachment read failed -- aborting configuration parse\n");
      delete cfg;
      xmlFreeDoc(doc);
      return NULL;
    }
  }
  xmlFreeDoc(doc);

  return cfg;
}

static void xmlnode_set_constflag(constEnum constFlag, xmlNodePtr node) {
  switch (constFlag) {
    case VAR:
      xmlSetProp(node, (xmlChar *)"type", (xmlChar *)"VAR");
      break;
    case CONST:
      xmlSetProp(node, (xmlChar *)"type", (xmlChar *)"CONST");
      break;
    case COMMP:
      xmlSetProp(node, (xmlChar *)"type", (xmlChar *)"COMMP");
      break;
    case SUBP:
      xmlSetProp(node, (xmlChar *)"type", (xmlChar *)"SUBP");
      break;
    default:
      g_error("Internal error -- bad constFlag '%d'", (int)constFlag);
  }
}

static void module_parameter_to_xmlnode(const param *p, const module *m,
                                        int idx_param, xmlNodePtr parentnode,
                                        paramSpec *paramspec,
                                        gboolean constify) {
  xmlNodePtr node;
  char tempstr[80];

  g_assert(p);
  g_assert(parentnode);

  if (p->componentName) {
    node = xmlNewChild(parentnode, NULL, (xmlChar *)"name-param", NULL);
    if (paramspec) {
      xmlSetProp(node, (xmlChar *)"name", (xmlChar *)paramspec->name);
    }
    xmlSetProp(node, (xmlChar *)"component", (xmlChar *)p->componentName);
  } else if (constify == TRUE && paramspec && paramspec->componentClassName) {
    node = xmlNewChild(parentnode, NULL, (xmlChar *)"name-param", NULL);
    if (paramspec) {
      xmlSetProp(node, (xmlChar *)"name", (xmlChar *)paramspec->name);
    }
    if (m && m->components && (idx_param < m->components->n)) {
      char buffer[512];
      const component *c = (const component *)m->components->list[idx_param];
      g_snprintf(buffer, 510, "%s? (a %s)", c->name, c->className());
      xmlSetProp(node, (xmlChar *)"component", (xmlChar *)buffer);
    } else {
      xmlSetProp(node, (xmlChar *)"component", (xmlChar *)"??");
    }
  } else if (constify == TRUE || (p->constFlag == CONST && p->bits == 1 &&
                                  p->ival == 0 && p->min == p->max)) {
    node = xmlNewChild(parentnode, NULL, (xmlChar *)"const-param", NULL);
    if (paramspec) {
      xmlSetProp(node, (xmlChar *)"name", (xmlChar *)paramspec->name);
    }
    g_snprintf(tempstr, 70, "%g", p->val);
    xmlSetProp(node, (xmlChar *)"value", (xmlChar *)tempstr);
  } else {
    node = xmlNewChild(parentnode, NULL, (xmlChar *)"param", NULL);
    if (paramspec) {
      xmlSetProp(node, (xmlChar *)"name", (xmlChar *)paramspec->name);
    }
    xmlnode_set_constflag(p->constFlag, node);
    g_snprintf(tempstr, 70, "%g", p->min);
    xmlSetProp(node, (xmlChar *)"min", (xmlChar *)tempstr);
    g_snprintf(tempstr, 70, "%g", p->max);
    xmlSetProp(node, (xmlChar *)"max", (xmlChar *)tempstr);
    g_snprintf(tempstr, 70, "%ld", p->bits);
    xmlSetProp(node, (xmlChar *)"bits", (xmlChar *)tempstr);
    g_snprintf(tempstr, 70, "%ld", p->ival);
    xmlSetProp(node, (xmlChar *)"ival", (xmlChar *)tempstr);
  }
}

static Ret_t module_to_xmlnode_template(const module *m,
                                        xmlNodePtr parentnode) {
  static char *fn = "module_to_xmlnode_template";
  xmlNodePtr node = xmlNewChild(parentnode, NULL, (xmlChar *)"module", NULL);
  paramSpec *paramspec = m->getParamSpec();
  const connectorSpec *connspec = m->getConnectorSpec();
  xmlNodePtr params_node, atts_node;

  if (!paramspec) {
    logError(fn);
    logPrintf("  module class '%s' doesn't have a paramSpec\n", m->className());
    return RET_ERROR;
  }

  xmlSetProp(node, (xmlChar *)"type", (xmlChar *)m->className());

  if (m->context) {
    xmlSetProp(node, (xmlChar *)"context", (xmlChar *)m->context->ctxName);
  }

  params_node = xmlNewChild(node, NULL, (xmlChar *)"parameters", NULL);

  xmlSetProp(params_node, (xmlChar *)"usenames", (xmlChar *)"1");

  for (int i = 0; i < m->numParams(); i++) {
    xmlNodePtr pnode;
    char buff[256];

    g_assert(paramspec[i].name);

    if (paramspec[i].componentClassName) {
      pnode = xmlNewChild(params_node, NULL, (xmlChar *)"name-param", NULL);
      xmlSetProp(pnode, (xmlChar *)"name", (xmlChar *)paramspec[i].name);
      g_snprintf(buff, 255, "(%s name)",
                 (xmlChar *)paramspec[i].componentClassName);
      xmlSetProp(pnode, (xmlChar *)"component", (xmlChar *)buff);
    } else {
      pnode = xmlNewChild(params_node, NULL, (xmlChar *)"const-param", NULL);
      xmlSetProp(pnode, (xmlChar *)"name", (xmlChar *)paramspec[i].name);
      if (paramspec[i].description) {
        xmlSetProp(pnode, (xmlChar *)"description",
                   (xmlChar *)paramspec[i].description);
      }
      g_snprintf(buff, 255, "%g", paramspec[i].default_val);
      xmlSetProp(pnode, (xmlChar *)"value", (xmlChar *)buff);
    }
  }

  atts_node = xmlNewChild(node, NULL, (xmlChar *)"connectors", NULL);

  for (int i = 0; i < m->numConnectors(); i++) {
    xmlNodePtr anode =
        xmlNewChild(atts_node, NULL, (xmlChar *)"connector", NULL);
    if (connspec && connspec->name) {
      xmlSetProp(anode, (xmlChar *)"name", (xmlChar *)connspec[i].name);
    }
    if (connspec && connspec->description) {
      xmlSetProp(anode, (xmlChar *)"description",
                 (xmlChar *)connspec[i].description);
    }
  }
  return RET_OK;
}

void d2kWriteXMLModuleTemplate(FILE *outfile, const char *modulename) {
  xmlDocPtr doc = xmlNewDoc((xmlChar *)"1.0");
  module *m = createModuleByName(modulename);

  if (!m) {
    g_error("No module by name '%s' known", modulename);
  }
  doc->xmlRootNode = xmlNewDocNode(doc, NULL, (xmlChar *)"modules", NULL);

  if (RET_OK == module_to_xmlnode_template(m, doc->xmlRootNode)) {
    xmlDocDump(outfile, doc);
  }
  xmlFreeDoc(doc);
  delete m;
}

static void module_to_xmlnode(module *m, xmlNodePtr parentnode,
                              gboolean constify) {
  xmlNodePtr node = xmlNewChild(parentnode, NULL, (xmlChar *)"module", NULL);

  if (!m->name) {
    m->name = g_strdup_printf("%s-%d", m->className(), m->ref);
  }
  xmlSetProp(node, (xmlChar *)"name", (xmlChar *)m->name);

  xmlSetProp(node, (xmlChar *)"type", (xmlChar *)m->className());

  if (m->context) {
    xmlSetProp(node, (xmlChar *)"context", (xmlChar *)m->context->ctxName);
  }
  {
    paramSpec *paramspec = m->getParamSpec();
    xmlNodePtr param_node =
        xmlNewChild(node, NULL, (xmlChar *)"parameters", NULL);

    if (paramspec) {
      xmlSetProp(param_node, (xmlChar *)"usenames", (xmlChar *)"1");
    }

    for (int i = 0; i < m->numParams(); i++) {
      module_parameter_to_xmlnode(m->getParam(i), m, i, param_node,
                                  (paramspec ? paramspec + i : NULL), constify);
    }
  }
}

static void module_attachment_to_xmlnode(const configuration *cfg,
                                         const attachment *att,
                                         xmlNodePtr att_node) {
  const module *from_module, *to_module;
  connectorSpec *from_connspec, *to_connspec;

  xmlChar temp[512];
  xmlNodePtr node = xmlNewChild(att_node, NULL, (xmlChar *)"attachment", NULL);

  g_assert(att);
  g_assert(att_node);

  if (cfg->modules) {
    from_module = cfg->getModule(att->moduleRef);
    g_assert(from_module);

    to_module = cfg->getModule(att->otherModuleRef);
    g_assert(to_module);
  } else {
    from_module = cfg->getPrototype(att->moduleRef);
    g_assert(from_module);

    to_module = cfg->getPrototype(att->otherModuleRef);
    g_assert(to_module);
  }

  from_connspec = from_module->getConnectorSpec();
  if (from_connspec) {
    g_snprintf((char *)temp, 510, "%s::%s", from_module->name,
               from_connspec[att->connectorID].name);
  } else {
    g_snprintf((char *)temp, 510, "%s::%d", from_module->name,
               att->connectorID);
  }
  xmlSetProp(node, (xmlChar *)"from", temp);

  to_connspec = to_module->getConnectorSpec();
  if (to_connspec) {
    g_snprintf((char *)temp, 510, "%s::%s", to_module->name,
               to_connspec[att->otherConnectorID].name);
  } else {
    g_snprintf((char *)temp, 510, "%s::%d", to_module->name,
               att->otherConnectorID);
  }
  xmlSetProp(node, (xmlChar *)"to", temp);

  xmlnode_set_constflag(att->constFlag, node);

  switch (att->whichSide) {
    case module::LEFT:
      xmlSetProp(node, (xmlChar *)"whichSide", (xmlChar *)"left");
      break;
    case module::RIGHT:
      xmlSetProp(node, (xmlChar *)"whichSide", (xmlChar *)"right");
      break;
    case module::INHERIT:
      xmlSetProp(node, (xmlChar *)"whichSide", (xmlChar *)"inherit");
      break;
    default:
      g_error("Internal error -- illegal whichSide value");
  }
  module_parameter_to_xmlnode(&att->twist, NULL, 0, node, NULL, FALSE);
}

static void module_attachments_to_xmlnode(const configuration *cfg,
                                          const module *m, xmlNodePtr node) {
  int i;
  for (int i = 0; i < m->numAttachments(); i++) {
    module_attachment_to_xmlnode(cfg, m->getAttachment(i), node);
  }
}

int d2kWriteXMLConfigFile(const char *filename, configuration *cfg) {
  static char *fn = "";
  xmlNodePtr mnode, anode;
  xmlDocPtr doc = xmlNewDoc((xmlChar *)"1.0");
  doc->xmlRootNode =
      xmlNewDocNode(doc, NULL, (xmlChar *)"d2k-robot-configuration", NULL);
  mnode = xmlNewChild(doc->xmlRootNode, NULL, (xmlChar *)"modules", NULL);

  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module_to_xmlnode(cfg->getPrototype(i), mnode, FALSE);
  }
  anode = xmlNewChild(doc->xmlRootNode, NULL, (xmlChar *)"attachments", NULL);
  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module_attachments_to_xmlnode(cfg, cfg->getPrototype(i), anode);
  }
  if (-1 == xmlSaveFile(filename, doc)) {
    logError(fn);
    logPrintf("  failed to write '%s'", filename);
    xmlFreeDoc(doc);
    return 0;
  }
  xmlFreeDoc(doc);
  return 1;
}

int d2kWriteXMLConstConfigFile(const char *filename, configuration *cfg) {
  static char *fn = "";
  xmlNodePtr mnode, anode;
  xmlDocPtr doc = xmlNewDoc((xmlChar *)"1.0");
  doc->xmlRootNode =
      xmlNewDocNode(doc, NULL, (xmlChar *)"d2k-robot-configuration", NULL);
  mnode = xmlNewChild(doc->xmlRootNode, NULL, (xmlChar *)"modules", NULL);

  if (cfg->modules) {
    for (int i = 0; i < cfg->numModules(); i++) {
      module_to_xmlnode(cfg->getModule(i), mnode, TRUE);
    }
  } else {
    for (int i = 0; i < cfg->numPrototypes(); i++) {
      module_to_xmlnode(cfg->getPrototype(i), mnode, TRUE);
    }
  }
  anode = xmlNewChild(doc->xmlRootNode, NULL, (xmlChar *)"attachments", NULL);
  for (int i = 0; i < cfg->numPrototypes(); i++) {
    module_attachments_to_xmlnode(cfg, cfg->getPrototype(i), anode);
  }
  if (-1 == xmlSaveFile(filename, doc)) {
    logError(fn);
    logPrintf("  failed to write '%s'", filename);
    xmlFreeDoc(doc);
    return 0;
  }
  xmlFreeDoc(doc);
  return 1;
}
