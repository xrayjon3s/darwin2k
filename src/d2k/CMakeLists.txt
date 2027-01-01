add_subdirectory(d2kcore)
add_subdirectory(modules)
add_subdirectory(collision)
add_subdirectory(ctrl)
add_subdirectory(plan)
add_subdirectory(terrain)
add_subdirectory(metrics)
add_subdirectory(sensors)
add_subdirectory(disp)
add_subdirectory(db)

# Everything a simulation program needs, apart from a display.
add_library(d2k_all INTERFACE)
target_link_libraries(d2k_all INTERFACE
  d2ktypes coll metric modules terrain ctrl plan sensors d2k dynoAux dyno)

add_subdirectory(eval)
add_subdirectory(apl)
add_subdirectory(pm)
add_subdirectory(agent)
add_subdirectory(test)
