# The program d2k: everything a script or an agent needs, with JSON output.
d2k_add_program(d2kAgent
  SOURCES agentMain.cxx commands.cxx
  DEPENDS synNoDisp pmCore d2k_all)
set_target_properties(d2kAgent PROPERTIES OUTPUT_NAME d2k)
