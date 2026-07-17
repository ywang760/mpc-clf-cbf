cmake_minimum_required(VERSION 3.16)
project(mpc_cbf)
set_property(GLOBAL PROPERTY mpc_cbf_ADDED "ON")

set(CMAKE_CXX_STANDARD 17)

# add local library
get_property(is_common_ADDED GLOBAL PROPERTY common_ADDED)
if(NOT is_common_ADDED)
    add_subdirectory(../common ${CMAKE_CURRENT_BINARY_DIR}/common)
endif()

get_property(is_mpc_ADDED GLOBAL PROPERTY mpc_ADDED)
if(NOT is_mpc_ADDED)
    add_subdirectory(../mpc ${CMAKE_CURRENT_BINARY_DIR}/mpc)
endif()

get_property(is_cbf_ADDED GLOBAL PROPERTY cbf_ADDED)
if(NOT is_cbf_ADDED)
    add_subdirectory(../cbf ${CMAKE_CURRENT_BINARY_DIR}/cbf EXCLUDE_FROM_ALL)
endif()

if(NOT TARGET cxxopts)
    add_subdirectory(../../../third_party/cxxopts
            ${CMAKE_CURRENT_BINARY_DIR}/cxxopts)
endif()

# add libraries

# optimization base classes
add_library(mpc_cbf_optimization_MPCCBFQPOperationsBase SHARED src/optimization/MPCCBFQPOperationsBase.cpp)
target_include_directories(mpc_cbf_optimization_MPCCBFQPOperationsBase PUBLIC include)
target_link_libraries(mpc_cbf_optimization_MPCCBFQPOperationsBase PUBLIC
        mpc_optimization_PiecewiseBeizerMPCQPOperations)

add_library(mpc_cbf_optimization_MPCCBFQPGeneratorBase SHARED src/optimization/MPCCBFQPGeneratorBase.cpp)
target_include_directories(mpc_cbf_optimization_MPCCBFQPGeneratorBase PUBLIC include)
target_link_libraries(mpc_cbf_optimization_MPCCBFQPGeneratorBase PUBLIC
        mpc_cbf_optimization_MPCCBFQPOperationsBase
        mpc_optimization_PiecewiseBezierMPCQPGenerator)

add_library(mpc_cbf_detail_ConnectivityCBF SHARED src/detail/ConnectivityCBF.cpp)
target_include_directories(mpc_cbf_detail_ConnectivityCBF PUBLIC include)
target_link_libraries(mpc_cbf_detail_ConnectivityCBF PUBLIC
    ginac
    cln
    math_Helpers
    common_Logging
    model_DoubleIntegratorXYYaw
)

# Connectivity-specific implementation
add_library(mpc_cbf_optimization_ConnectivityMPCCBFQPOperations SHARED src/optimization/ConnectivityMPCCBFQPOperations.cpp)
target_include_directories(mpc_cbf_optimization_ConnectivityMPCCBFQPOperations PUBLIC include)
target_link_libraries(mpc_cbf_optimization_ConnectivityMPCCBFQPOperations PUBLIC
        mpc_cbf_optimization_MPCCBFQPOperationsBase
        mpc_optimization_PiecewiseBeizerMPCQPOperations
        mpc_cbf_detail_ConnectivityCBF)

add_library(mpc_cbf_optimization_ConnectivityMPCCBFQPGenerator SHARED src/optimization/ConnectivityMPCCBFQPGenerator.cpp)
target_include_directories(mpc_cbf_optimization_ConnectivityMPCCBFQPGenerator PUBLIC include)
target_link_libraries(mpc_cbf_optimization_ConnectivityMPCCBFQPGenerator PUBLIC
        mpc_cbf_optimization_MPCCBFQPGeneratorBase
        mpc_cbf_optimization_ConnectivityMPCCBFQPOperations
        mpc_optimization_PiecewiseBeizerMPCQPOperations
        mpc_optimization_PiecewiseBezierMPCQPGenerator
        mpc_cbf_detail_ConnectivityCBF)

add_library(mpc_cbf_controller_ConnectivityIMPCCBF SHARED src/controller/ConnectivityIMPCCBF.cpp)
target_include_directories(mpc_cbf_controller_ConnectivityIMPCCBF PUBLIC include)
target_link_libraries(mpc_cbf_controller_ConnectivityIMPCCBF PUBLIC
        mpc_cbf_optimization_ConnectivityMPCCBFQPGenerator
        qpcpp_solvers_CPLEX)


# Connectivity Example using Iterative MPC CBF
add_executable(mpc_cbf_examples_MPCCBFFormationControl_example examples/connectivity/MPCCBFFormationControl_example.cpp)
target_include_directories(mpc_cbf_examples_MPCCBFFormationControl_example PUBLIC include ../../../third_party/json/single_include)
target_link_libraries(mpc_cbf_examples_MPCCBFFormationControl_example PUBLIC
        mpc_cbf_controller_ConnectivityIMPCCBF
        model_DoubleIntegratorXYYaw
        math_collision_shapes_AlignedBoxCollisionShape
        math_Geometry
        math_Random
        cxxopts
        common_Logging
        spdlog::spdlog_header_only)

target_include_directories(mpc_cbf_detail_ConnectivityCBF PUBLIC
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../math/include
)
