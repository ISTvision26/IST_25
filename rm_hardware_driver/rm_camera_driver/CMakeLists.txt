cmake_minimum_required(VERSION 3.10)
project(rm_camera_driver)

# 设置编译器
## C++14
set(CMAKE_CXX_STANDARD 14)
## 启用所有警告
add_compile_options(-Wall -Wextra -Wpedantic)
## 为 clangd 导出编译选项
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 查找依赖
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
## 大华
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/include)
# link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib)
# link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/GenICam/bin/Linux64_x64)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64/GenICam/bin/Linux64_x64)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64/GenICam/bin)

# Build
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/dahua_camera_node.cpp
)

message(DIRECTORY)

# target_link_directories(${PROJECT_NAME} PUBLIC 3rdparty/lib)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64)
  target_link_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64/GenICam/bin/Linux64_x64)
  install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64/
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/amd64/GenICam/bin/Linux64_x64/
    DESTINATION lib
  )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64)
  target_link_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64/GenICam/bin)
  install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64/
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/lib/arm64/GenICam/bin/
    DESTINATION lib
  )
else()
  message(FATAL_ERROR "Unsupport host system architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

target_link_libraries(${PROJECT_NAME}
  libMVSDK.so
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN ist::camera_driver::DahuaCameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)


# Install
ament_auto_package (
    INSTALL_TO_SHARE
    config
    launch
)
