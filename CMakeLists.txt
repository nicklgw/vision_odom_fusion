cmake_minimum_required(VERSION 3.10)
project(vision_odom_fusion)

set(CMAKE_CXX_STANDARD 14)

find_package(Protobuf REQUIRED)
find_package(brclcpp REQUIRED)
find_package(bros_stdmsg REQUIRED) 

file(GLOB ALL_PROTOS proto/*.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${ALL_PROTOS})
add_library(vision_odom_fusion_proto SHARED ${PROTO_SRCS} ${PROTO_HDRS}) 

list(APPEND CMAKE_PREFIX_PATH "/usr/local/bzl_robot/lib/cmake/navigation-proto/") 
find_package(navigation-proto REQUIRED) 
include_directories(${navigation-proto_INCLUDE_DIR}) 

include_directories( include ) 

add_executable(vision_odom_fusion src/main.cpp src/vision_odom_fusion.cpp)
target_include_directories(vision_odom_fusion PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(vision_odom_fusion vision_odom_fusion_proto navigation-proto message_filters bros_stdmsg brclcpp)

