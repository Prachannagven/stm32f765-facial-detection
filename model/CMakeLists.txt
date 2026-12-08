cmake_minimum_required(VERSION 3.16)
project(face_detect C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(FD_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(FD_CASCADE ${FD_DIR}/data/cascades/haarcascade_frontalface_default.xml CACHE FILEPATH "Cascade XML for the main build")
set(FD_STAGES 0 CACHE STRING "Truncate cascade to N stages (0 = all)")
set(FD_BASE_W 160 CACHE STRING "Detector base width")
set(FD_BASE_H 120 CACHE STRING "Detector base height")
set(FD_HOT_BYTES 16384 CACHE STRING "DTCM bytes for hot cascade stages")
math(EXPR FD_STRIDE "${FD_BASE_W} + 1")

set(FD_SRC
  ${FD_DIR}/src/vision/image.cpp ${FD_DIR}/src/vision/detect.cpp ${FD_DIR}/src/vision/group.cpp
  ${FD_DIR}/src/track/tracker.cpp ${FD_DIR}/src/app/app.cpp)
set(FD_FLAGS -fno-exceptions -fno-rtti -Wall -Wextra)

# fd_variant(<name> <xml> <header dir>) -> static library fd_<name> built against that cascade.
function(fd_variant name xml gendir)
  add_custom_command(OUTPUT ${gendir}/face_cascade.h
    COMMAND ${CMAKE_COMMAND} -E make_directory ${gendir}
    COMMAND ${Python3_EXECUTABLE} ${FD_DIR}/tools/cascade_convert.py ${xml} ${gendir}/face_cascade.h
            --stages ${FD_STAGES} --stride ${FD_STRIDE} --hot-bytes ${FD_HOT_BYTES}
    DEPENDS ${xml} ${FD_DIR}/tools/cascade_convert.py)
  add_library(fd_${name} STATIC ${FD_SRC} ${gendir}/face_cascade.h)
  target_include_directories(fd_${name} PUBLIC ${FD_DIR}/src ${FD_DIR}/src/vision ${FD_DIR}/src/track ${FD_DIR}/src/app ${gendir})
  target_compile_definitions(fd_${name} PUBLIC FD_BASE_W=${FD_BASE_W} FD_BASE_H=${FD_BASE_H})
  target_compile_options(fd_${name} PRIVATE ${FD_FLAGS})
endfunction()

# Main cascade -> model/generated/face_cascade.h (the header the firmware uses).
fd_variant(main ${FD_CASCADE} ${FD_DIR}/generated)

if(CMAKE_CROSSCOMPILING)
  # Target: firmware/toolchain-arm.cmake. Link fd_main into the CubeMX project; it needs the
  # CMSIS device header (stm32f7xx.h) on the include path, e.g. -DFD_CMSIS_INCLUDES="a;b".
  target_include_directories(fd_main PUBLIC ${FD_CMSIS_INCLUDES})
  target_compile_definitions(fd_main PUBLIC STM32F765xx)
  target_sources(fd_main PRIVATE ${FD_DIR}/src/app/camera_stm32.cpp)
  return()
endif()

enable_testing()
set(FD_VARIANTS default alt2 lbp)
set(FD_XML_default ${FD_DIR}/data/cascades/haarcascade_frontalface_default.xml)
set(FD_XML_alt2 ${FD_DIR}/data/cascades/haarcascade_frontalface_alt2.xml)
set(FD_XML_lbp ${FD_DIR}/data/cascades/lbpcascade_frontalface_improved.xml)
foreach(v ${FD_VARIANTS})
  fd_variant(${v} ${FD_XML_${v}} ${CMAKE_BINARY_DIR}/gen_${v})
  add_executable(fd_host_${v} ${FD_DIR}/host/main.cpp)
  target_link_libraries(fd_host_${v} fd_${v})
  target_compile_options(fd_host_${v} PRIVATE ${FD_FLAGS})
  add_test(NAME bitexact_${v} COMMAND sh ${FD_DIR}/host/bitexact.sh $<TARGET_FILE:fd_host_${v}> ${FD_XML_${v}} ${FD_DIR}/data/eval)
endforeach()
add_executable(fd_tests ${FD_DIR}/host/tests.cpp)
target_link_libraries(fd_tests fd_default)
target_compile_options(fd_tests PRIVATE ${FD_FLAGS})
add_test(NAME unit COMMAND fd_tests)
