cmake_minimum_required(VERSION 3.8)
project(idmp_ros)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -ggdb -fopenmp -fopenacc")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -fopenmp")

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(image_geometry REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem thread system program_options)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetDistanceGradient.srv"
  DEPENDENCIES builtin_interfaces
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(idmp
  src/IDMP_main.cpp
  src/IDMP/gp.cpp
  src/IDMP/octree.cpp
  src/IDMP/IDMP.cpp
)

target_include_directories(idmp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(idmp
  rclcpp
  builtin_interfaces
  sensor_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
  tf2_ros
  tf2_eigen
  image_geometry
)

target_include_directories(idmp PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

target_link_libraries(idmp
  "${cpp_typesupport_target}"
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${Boost_LIBRARIES}
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)

add_executable(cloud_filter src/cloud_filter_node.cpp)
ament_target_dependencies(cloud_filter
  rclcpp sensor_msgs pcl_conversions tf2_ros tf2_eigen
)
target_include_directories(cloud_filter PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(cloud_filter ${PCL_LIBRARIES})

install(TARGETS idmp cloud_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
