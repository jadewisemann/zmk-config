# Copyright (c) 2025 The ZMK Contributors
# SPDX-License-Identifier: MIT

zephyr_library()
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
add_subdirectory(src/split)
add_subdirectory(src/events)
# The TDMA/FHSS link is in esb.c of the sdk-nrf ESB library, which the nrf
# module builds before this one (zephyr/module.yml depends on nrf). Build our
# copy (esb/subsys/esb/esb.c) in its place so link fixes live in this repo.
# config-esb/west.yml pins sdk-nrf to the revision the other files in esb/
# were copied from, so the rest of the library matches.
if(CONFIG_ESB)
  set(nrf_esb_dir ${ZEPHYR_NRF_MODULE_DIR}/subsys/esb)
  set(our_esb_c ${CMAKE_CURRENT_SOURCE_DIR}/esb/subsys/esb/esb.c)
  get_property(nrf_esb_targets DIRECTORY ${nrf_esb_dir} PROPERTY BUILDSYSTEM_TARGETS)
  set(replaced FALSE)
  foreach(t ${nrf_esb_targets})
    get_property(srcs TARGET ${t} PROPERTY SOURCES)
    set(new_srcs)
    foreach(s ${srcs})
      if(s STREQUAL "esb.c" OR s STREQUAL "${nrf_esb_dir}/esb.c")
        list(APPEND new_srcs ${our_esb_c})
        set(replaced TRUE)
      else()
        list(APPEND new_srcs ${s})
      endif()
    endforeach()
    set_property(TARGET ${t} PROPERTY SOURCES ${new_srcs})
  endforeach()
  if(NOT replaced)
    message(FATAL_ERROR "zmk-split-esb: esb.c not found in ${nrf_esb_dir} targets (${nrf_esb_targets})")
  endif()
  message(STATUS "zmk-split-esb: ESB link built from ${our_esb_c}")
endif()
