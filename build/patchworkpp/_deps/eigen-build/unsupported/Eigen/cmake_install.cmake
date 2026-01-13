# Install script for directory: /home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/insia/lidar_ws/install/patchworkpp")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE FILE FILES
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/AdolcForward"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/AlignedVector3"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/ArpackSupport"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/AutoDiff"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/BVH"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/EulerAngles"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/FFT"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/IterativeSolvers"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/KroneckerProduct"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/LevenbergMarquardt"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/MatrixFunctions"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/MoreVectorization"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/MPRealSupport"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/NonLinearOptimization"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/NumericalDiff"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/OpenGLSupport"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/Polynomials"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/Skyline"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/SparseExtra"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/SpecialFunctions"
    "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/Splines"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Devel" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/eigen3/unsupported/Eigen" TYPE DIRECTORY FILES "/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-src/unsupported/Eigen/src" FILES_MATCHING REGEX "/[^/]*\\.h$")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  # Include the install script for each subdirectory.
  include("/home/insia/lidar_ws/build/patchworkpp/_deps/eigen-build/unsupported/Eigen/CXX11/cmake_install.cmake")

endif()

