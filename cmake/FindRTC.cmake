# Finds RTC (Real-Time Communications, an IPC library); defines RTC::RTC.
# Set RTC_ROOT to its install directory. Not tested yet: RTC is hard to find.
find_path(RTC_INCLUDE_DIR rtc.h)
find_library(RTC_LIBRARY rtc)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(RTC REQUIRED_VARS
  RTC_LIBRARY RTC_INCLUDE_DIR)

if(RTC_FOUND AND NOT TARGET RTC::RTC)
  add_library(RTC::RTC UNKNOWN IMPORTED)
  set_target_properties(RTC::RTC PROPERTIES
    IMPORTED_LOCATION ${RTC_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${RTC_INCLUDE_DIR})
endif()
mark_as_advanced(RTC_INCLUDE_DIR RTC_LIBRARY)
