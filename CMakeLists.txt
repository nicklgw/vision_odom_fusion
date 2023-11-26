cmake_minimum_required(VERSION 3.10)
project(vision_odom_fusion VERSION 1.7)

set(CMAKE_CXX_STANDARD 14)

# DEBIAN_VERSION
execute_process(COMMAND date "+%F %T%z" OUTPUT_VARIABLE TIMESTAMP OUTPUT_STRIP_TRAILING_WHITESPACE) 
execute_process(COMMAND date "+%Y%m%d" OUTPUT_VARIABLE YYYYMMDD OUTPUT_STRIP_TRAILING_WHITESPACE) 
execute_process(COMMAND git log -1 --pretty=%h OUTPUT_VARIABLE COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE) 
execute_process(COMMAND git rev-parse --abbrev-ref HEAD OUTPUT_VARIABLE BRANCH OUTPUT_STRIP_TRAILING_WHITESPACE)

set(DEBIAN_VERSION ${PROJECT_VERSION}.${YYYYMMDD}-${COMMIT})
add_definitions(-DDEBIAN_VERSION=\"${DEBIAN_VERSION}\" -DTIMESTAMP=\"${TIMESTAMP}\" -DBRANCH=\"${BRANCH}\")

find_package(Protobuf REQUIRED)
find_package(brclcpp REQUIRED)
find_package(bros_stdmsg REQUIRED) 

file(GLOB ALL_PROTOS proto/*.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${ALL_PROTOS})

list(APPEND CMAKE_PREFIX_PATH "/usr/local/bzl_robot/lib/cmake/navigation-proto/") 
find_package(navigation-proto REQUIRED) 
include_directories(${navigation-proto_INCLUDE_DIR}) 

include_directories( include ) 

add_executable(vision_odom_fusion src/main.cpp src/vision_odom_fusion.cpp ${PROTO_SRCS})
target_include_directories(vision_odom_fusion PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(vision_odom_fusion navigation-proto message_filters bros_stdmsg brclcpp)

