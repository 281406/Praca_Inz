# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "/home/god/Work/nrf_channel_sounding/ras_initiator")
  file(MAKE_DIRECTORY "/home/god/Work/nrf_channel_sounding/ras_initiator")
endif()
file(MAKE_DIRECTORY
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/ras_initiator"
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix"
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/tmp"
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/src/ras_initiator-stamp"
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/src"
  "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/src/ras_initiator-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/src/ras_initiator-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/god/Work/nrf_channel_sounding/ras_initiator/build/_sysbuild/sysbuild/images/ras_initiator-prefix/src/ras_initiator-stamp${cfgdir}") # cfgdir has leading slash
endif()
