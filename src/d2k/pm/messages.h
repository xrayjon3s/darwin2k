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
//   $Id: messages.h,v 1.9 2002/01/29 08:10:16 xrayjones Exp $
//
// Change history:
//   $Log: messages.h,v $
//   Revision 1.9  2002/01/29 08:10:16  xrayjones
//   Reorganization
//
//   Revision 1.8  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.7  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCmessages_h
#define INCmessages_h

#include <string>

#ifdef D2K_INTERNAL
#include <metric.h>
#else
#include <darwin2k/metric.h>
#endif

/// the name of the population manager's messageLink
#define PM_NAME "populationManager"

#define MAX_METRICS 256

/** Numbers of the messages between the population manager (PM), the evaluators,
 * and the programs that control the PM.  New ones go to the end. */
enum messageId {
  /// evaluator to PM: wants a configuration; no data
  EVAL_READY_MSG_ID,
  /** PM to evaluator, or handOfGod to PM: a configuration; made by
   * packCfgMessage() */
  CFG_MSG_ID,
  /// evaluator to PM: evaluationResult
  EVAL_RESULT_MSG_ID,
  /// PM to evaluator: evaluatorInitData
  EVAL_INIT_MSG_ID,
  /// evaluator to PM, after it has connected; no data
  EVAL_STARTUP_MSG_ID,
  /// PM to evaluator, after evaluatorInitData: metricSpecifierList
  METRIC_SPEC_MSG_ID,
  /// PM to evaluator: exit; no data
  EVAL_KILL_MSG_ID,
  /// pmCmd to PM: pmCmdMsg
  PM_CMD_MSG_ID
};

/// a configuration to evaluate
class cfgMsgData {
 public:
  int id;                       // unique id for configuration
  char useMetric[MAX_METRICS];  // whether a metric is needed now
  std::string text;             // made by cfgToText()
};

std::string packCfgMessage(const cfgMsgData &msg);
/// returns 0 if the data are too short
int unpackCfgMessage(const std::string &data, cfgMsgData *msg);

/// the metrics of a configuration
class evaluationResult {
 public:
  enum { MAX = sizeof(metricSpecifierList::specs) / sizeof(metricSpecifier) };
  int id;           // cfg id
  int numMetrics;   // # metrics actually used
  double raw[MAX];  // raw fitness values
  double std[MAX];  // standardized fitness values
  double adj[MAX];
};

class evaluatorInitData {
 public:
  char evalType[80];
  char evalParamFile[200];  // includes the component database
};

class pmCmdMsg {
 public:
  enum { EMPTY = 0, EXIT, NEXT_GROUP, DECIMATE, SET_VAR, WRITE_SETS };
  int cmd;
  int ival;
  double dval;
  char str[100];
};

#endif /* INCmessages_h */
