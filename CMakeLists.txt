cmake_minimum_required(VERSION 3.10)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

project(rosx_introspection LANGUAGES CXX VERSION 3.1.3)

# create compile_commands.json
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CMAKE_POSITION_INDEPENDENT_CODE "Set -fPIC" ON)
option(ROSX_PYTHON_BINDINGS "Build Python bindings using nanobind" OFF)
option(ROSX_HAS_JSON "Add JSON converters" ON)

include(cmake/CPM.cmake)

find_package(ament_cmake QUIET)

if (ament_cmake_FOUND)
    set(USING_ROS2 TRUE)
    find_package(rosbag2_cpp REQUIRED)
    find_package(ament_index_cpp REQUIRED)
    find_package(rclcpp REQUIRED)

    set(EXTRA_SRC
       src/ros_utils/message_definition_cache.cpp
       src/ros_utils/ros2_helpers.cpp)
endif()


###############################################
## Declare a C++ library
###############################################
add_library(rosx_introspection
    ${SRC_FILES}
    src/ros_type.cpp
    src/ros_field.cpp
    src/stringtree_leaf.cpp
    src/ros_message.cpp
    src/ros_parser.cpp
    src/deserializer.cpp
    src/serializer.cpp
    src/flat_message_writer.cpp
    src/json_message_writer.cpp
    src/msgpack_utils.cpp
    src/msgpack_message_writer.cpp
    src/idl_parser.cpp
    src/walk_plan.cpp
    ${EXTRA_SRC}
    )

target_include_directories(rosx_introspection PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(rosx_introspection PUBLIC cxx_std_20)


if(USING_ROS2)
    target_link_libraries(rosx_introspection PUBLIC
        ament_index_cpp::ament_index_cpp
        rclcpp::rclcpp
        rosbag2_cpp::rosbag2_cpp
    )
endif()

if(ROSX_HAS_JSON)
    find_package(RapidJSON QUIET)

    if(NOT RapidJSON_FOUND)
        message(STATUS "Downloading RapidJSON with CPM")
        CPMAddPackage(NAME rapidjson
            GIT_TAG v1.1.0
            GITHUB_REPOSITORY "Tencent/rapidjson"
            OPTIONS "RAPIDJSON_BUILD_EXAMPLES OFF" "RAPIDJSON_BUILD_TESTS OFF" "RAPIDJSON_BUILD_DOC OFF")
    endif()

    target_compile_definitions(rosx_introspection PRIVATE ROSX_HAS_JSON)
    if(NOT USING_ROS2)
        if(TARGET rapidjson)
            target_link_libraries(rosx_introspection PRIVATE rapidjson)
        elseif(RapidJSON_INCLUDE_DIRS)
            target_include_directories(rosx_introspection PRIVATE ${RapidJSON_INCLUDE_DIRS})
        endif()
    endif()

endif(ROSX_HAS_JSON)


###############################################
## Install and Tests
###############################################
if(BUILD_TESTING)
    enable_testing()

    if(USING_ROS2)
        find_package(ament_cmake_gtest REQUIRED)
        find_package(sensor_msgs REQUIRED)
        find_package(geometry_msgs REQUIRED)

        ament_add_gtest(rosx_introspection_test
            test/test_parser.cpp
            test/test_ros2.cpp )

        target_link_libraries(rosx_introspection_test
            rosx_introspection
            ${sensor_msgs_TARGETS}
            ${geometry_msgs_TARGETS}
            )

        target_include_directories(rosx_introspection_test PUBLIC
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

        ament_add_gtest(parser_test
            test/test_parser.cpp
            test/test_encoding.cpp
            test/test_msgpack.cpp
            test/test_skip.cpp)

        target_link_libraries(parser_test rosx_introspection)
        target_include_directories(parser_test PUBLIC
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

        ament_add_gtest(idl_parser_test
            test/test_idl.cpp)

        target_link_libraries(idl_parser_test rosx_introspection)
        target_include_directories(idl_parser_test PUBLIC
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
    else()
        find_package(GTest REQUIRED)

        add_executable(parser_test
                test/test_parser.cpp
                test/test_encoding.cpp
                test/test_msgpack.cpp
                test/test_skip.cpp)

        target_link_libraries(parser_test rosx_introspection GTest::GTest GTest::Main)
        target_include_directories(parser_test PUBLIC
                    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
        add_test(NAME parser_test COMMAND parser_test)

        add_executable(idl_parser_test
                test/test_idl.cpp)

        target_link_libraries(idl_parser_test rosx_introspection GTest::GTest GTest::Main)
        target_include_directories(idl_parser_test PUBLIC
                    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
        add_test(NAME idl_parser_test COMMAND idl_parser_test)
    endif()

    add_executable(idl_benchmark test/benchmark_idl.cpp)
    target_link_libraries(idl_benchmark rosx_introspection)
    target_include_directories(idl_benchmark PUBLIC
                $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

    add_executable(walk_benchmark test/benchmark_walk.cpp)
    target_link_libraries(walk_benchmark rosx_introspection)

endif(BUILD_TESTING)

###############################################
## Benchmarks
###############################################
option(BUILD_BENCHMARKS "Build benchmark executables" OFF)
if(BUILD_BENCHMARKS)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
    pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)

    CPMAddPackage(
        NAME mcap
        GIT_TAG releases/cpp/v2.1.3
        GITHUB_REPOSITORY "foxglove/mcap"
        DOWNLOAD_ONLY YES
    )

    add_executable(mcap_benchmark test/benchmark_mcap.cpp)
    target_link_libraries(mcap_benchmark rosx_introspection PkgConfig::LZ4 PkgConfig::ZSTD)
    target_include_directories(mcap_benchmark PRIVATE ${mcap_SOURCE_DIR}/cpp/mcap/include)
endif()

if(USING_ROS2)
    ament_export_targets(rosx_introspectionTargets HAS_LIBRARY_TARGET)
    ament_export_dependencies(ament_index_cpp rosbag2_cpp)
    ament_package()
endif(USING_ROS2)

include(GNUInstallDirs)
install(
    DIRECTORY include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(TARGETS rosx_introspection
    EXPORT rosx_introspectionTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

# Python bindings
if(ROSX_PYTHON_BINDINGS)
    add_subdirectory(python)
endif()
