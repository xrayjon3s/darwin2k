# RAPID collision detection (S. Gottschalk, UNC). See the license in RAPID.h.
d2k_add_library(rapid
  SOURCES
    RAPID.C
    build.C
    collide.C
    overlap.C
  HEADERS
    RAPID.h
    RAPID_private.h)
