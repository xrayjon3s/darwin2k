d2k_add_library(metric
  SOURCES metrics.cxx
  HEADERS metrics.h
  DEPENDS coll ctrl d2k modules)

# Metrics that only carry values, for programs that never evaluate anything
d2k_add_library(metricStub
  SOURCES metricsStub.cxx
  DEPENDS coll ctrl d2k modules)
