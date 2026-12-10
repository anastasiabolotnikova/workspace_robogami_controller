cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME WorkspaceRobogamiController)
set(PROJECT_DESCRIPTION "Robogami arm workspace: offline analysis and checking controller")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

find_description_package(torso_description)

add_subdirectory(src)

set(AROBASE "@")
set(WORKSPACE_REPO_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
configure_file(etc/WorkspaceRobogamiController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/WorkspaceRobogamiController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/WorkspaceRobogamiController.yaml"
        DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
