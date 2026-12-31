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
//////////////////////////////////////////////////////////////////////

#ifndef INCcfgEvaluation_h
#define INCcfgEvaluation_h

#include <memory>

#include <messages.h>

class configuration;
class evaluator;

/** Creates an evaluator from its parameter file, with metrics as the population
 * manager wants them. */
std::unique_ptr<evaluator> createEvaluator(const char *filename,
                                           const metricSpecifierList &metrics);

/** Simulates a copy of a configuration, and computes the metrics.
 * @param useMetric for each metric, whether it is needed now
 * @return 0 if it couldn't be simulated; the result is the worst one then */
int evaluateCfg(evaluator *ev, const configuration &cfg, const char *useMetric,
                evaluationResult *result);

/// Makes the result of a configuration that can't be evaluated.
void setWorstResult(int id, int numMetrics, evaluationResult *result);

#endif /* INCcfgEvaluation_h */
