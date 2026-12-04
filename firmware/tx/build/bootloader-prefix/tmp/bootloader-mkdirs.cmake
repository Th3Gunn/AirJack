# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/thegunn/.espressif/v6.1.1/esp-idf/components/bootloader/subproject"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/tmp"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/src/bootloader-stamp"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/src"
  "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/thegunn/github/AirJack/firmware/tx/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
