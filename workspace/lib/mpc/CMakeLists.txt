cmake_minimum_required(VERSION 3.16)
project(mpc)
set_property(GLOBAL PROPERTY mpc_ADDED "ON")

set(CMAKE_CXX_STANDARD 17)

# add local library
get_property(is_splines_ADDED GLOBAL PROPERTY splines_ADDED)
if (NOT is_splines_ADDED)
    add_subdirectory(../splines ${CMAKE_CURRENT_BINARY_DIR}/splines)
endif ()

get_property(is_model_ADDED GLOBAL PROPERTY model_ADDED)
if(NOT is_model_ADDED)
    add_subdirectory(../model ${CMAKE_CURRENT_BINARY_DIR}/model)
endif()

get_property(is_qpcpp_ADDED GLOBAL PROPERTY qpcpp_ADDED)
if(NOT is_qpcpp_ADDED)
    add_subdirectory(../qpcpp ${CMAKE_CURRENT_BINARY_DIR}/qpcpp)
endif()

get_property(is_common_ADDED GLOBAL PROPERTY common_ADDED)
if(NOT is_common_ADDED)
    add_subdirectory(../common ${CMAKE_CURRENT_BINARY_DIR}/common)
endif()

# Add third-party dependencies
if(NOT TARGET cxxopts)
    add_subdirectory(../../../third_party/cxxopts
            ${CMAKE_CURRENT_BINARY_DIR}/cxxopts)
endif()

if (NOT TARGET spdlog)
    add_subdirectory(../../../third_party/spdlog
        ${CMAKE_CURRENT_BINARY_DIR}/spdlog)
endif()

# add libraries
add_library(mpc_optimization_PiecewiseBeizerMPCQPOperations SHARED src/optimization/PiecewiseBezierMPCQPOperations.cpp)
target_include_directories(mpc_optimization_PiecewiseBeizerMPCQPOperations PUBLIC include)
target_link_libraries(mpc_optimization_PiecewiseBeizerMPCQPOperations PUBLIC
        model_DoubleIntegrator
        splines_optimization_SingleParameterPiecewiseCurveQPGenerator
        splines_optimization_BezierQPOperations)

add_library(mpc_optimization_PiecewiseBezierMPCQPGenerator SHARED src/optimization/PiecewiseBezierMPCQPGenerator.cpp)
target_include_directories(mpc_optimization_PiecewiseBezierMPCQPGenerator PUBLIC include)
target_link_libraries(mpc_optimization_PiecewiseBezierMPCQPGenerator PUBLIC
        mpc_optimization_PiecewiseBeizerMPCQPOperations)



