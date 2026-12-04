# Fails when a public header names a count constant, since every count comes from HandDescription.
#   cmake -DINCLUDE_DIR=<public include directory> -P public_headers.cmake

cmake_minimum_required(VERSION 3.16)

set(pattern
  "k(Actuator|Joint|ActiveJoint|PassiveJoint|Task|OrientedTask|Finger|PalmTactile|Palm1Upper|Palm1Lower|Palm2)Count|kTactileTaxelsPerFinger")

file(GLOB_RECURSE headers "${INCLUDE_DIR}/*.hpp")
set(found "")
foreach(header IN LISTS headers)
  file(STRINGS ${header} lines REGEX "${pattern}")
  foreach(line IN LISTS lines)
    file(RELATIVE_PATH name ${INCLUDE_DIR} ${header})
    string(STRIP "${line}" line)
    string(APPEND found "  ${name}: ${line}\n")
  endforeach()
endforeach()

if(NOT found STREQUAL "")
  message(FATAL_ERROR "count constants in the public headers, read HandDescription instead:\n${found}")
endif()
