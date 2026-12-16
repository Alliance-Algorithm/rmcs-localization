cmake_minimum_required(VERSION 3.20)

project(rmcs_localization)

if(POLICY CMP0144)
    cmake_policy(SET CMP0144 OLD)
    set(CMAKE_POLICY_DEFAULT_CMP0144 OLD)
endif()
if(POLICY CMP0167)
    cmake_policy(SET CMP0167 OLD)
    set(CMAKE_POLICY_DEFAULT_CMP0167 OLD)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include(FetchContent)

set(BUILD_HELPER ON CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_PCL ON CACHE BOOL "" FORCE)
set(BUILD_WITH_TBB OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_FAST_GICP OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    small_gicp
    GIT_REPOSITORY https://github.com/koide3/small_gicp.git
    GIT_TAG v1.0.0
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(small_gicp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(small_gicp PRIVATE -w)
    target_include_directories(small_gicp SYSTEM PUBLIC
        $<BUILD_INTERFACE:${small_gicp_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    )
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation registration)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(OpenMP QUIET)
if(OpenMP_FOUND)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
endif()

# 纯 C++ 算法核心库（不依赖 rclcpp / ROS 2 消息，便于单元测试）
add_library(rmcs_localization_core STATIC
    src/localization/global_relocalizer.cc
    src/localization/relocalizer.cc
    src/localization/tracker.cc
    src/mapping/keyframe_graph.cc
    src/mapping/map_bundle.cc
    src/registration/pose_conditioning.cc
    src/registration/registration.cc
    src/registration/registration_quality.cc
    src/registration/scan_context.cc
)

target_include_directories(rmcs_localization_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(rmcs_localization_core PUBLIC
    Eigen3::Eigen
    small_gicp
    ${PCL_LIBRARIES}
)

if(OpenMP_FOUND)
    target_link_libraries(rmcs_localization_core PUBLIC OpenMP::OpenMP_CXX)
endif()

# 对外接口：定位状态话题与重定位服务
rosidl_generate_interfaces(${PROJECT_NAME}
    msg/LocalizationState.msg
    srv/Relocalize.srv
    srv/SaveMapBundle.srv
    DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(rmcs_localization_interfaces ${PROJECT_NAME} rosidl_typesupport_cpp)

# ROS 2 节点可执行文件（仅 src/app/ 依赖 rclcpp 与 ROS 消息）
# 可执行文件名与包名相同，CMake 目标名不能与 rosidl 生成的 ${PROJECT_NAME} 目标冲突
add_executable(rmcs_localization_node
    src/app/main.cc
    src/app/config.cc
    src/app/frontend_adapter.cc
    src/app/localization_node.cc
    src/app/publisher.cc
    src/app/reset_coordinator.cc
    src/app/trigger_service.cc
)
set_target_properties(rmcs_localization_node PROPERTIES OUTPUT_NAME rmcs_localization)

ament_target_dependencies(rmcs_localization_node
    geometry_msgs
    nav_msgs
    pcl_conversions
    pcl_ros
    rclcpp
    sensor_msgs
    std_srvs
    tf2
    tf2_eigen
    tf2_geometry_msgs
    tf2_ros
)

target_link_libraries(rmcs_localization_node
    rmcs_localization_core
    ${rmcs_localization_interfaces}
)

# 离线地图工具（零 ROS 依赖：动态残影清理 + 先验地图包/描述子生成）
add_library(rmcs_map_cleanup STATIC
    src/tools/cleanup_visibility.cc
)
target_link_libraries(rmcs_map_cleanup PUBLIC rmcs_localization_core)

add_executable(clean_map_bundle src/tools/clean_map_bundle.cc)
target_link_libraries(clean_map_bundle rmcs_map_cleanup)

add_executable(build_pcd_map_bundle src/tools/build_pcd_map_bundle.cc)
target_link_libraries(build_pcd_map_bundle rmcs_localization_core)

install(TARGETS rmcs_localization_node clean_map_bundle build_pcd_map_bundle
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch map
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    add_subdirectory(test)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
