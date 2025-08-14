cmake_minimum_required(VERSION 3.13)
project(idefix)
set(CMAKE_CXX_STANDARD 17)

# Inclusion des répertoires des en-têtes des bibliothèques tierces
include_directories("../vendor/glm/")
include_directories("../vendor/networking/include")
include_directories("../vendor/encoding/include")
include_directories("../vendor/networking/srcs")
include_directories("../vendor/encoding/srcs")

# Recherche et inclusion de la bibliothèque OpenCV
find_package(OpenCV)
if (OPENCV_FOUND)
  include_directories(${OpenCV_INCLUDE_DIRS})
endif()

# Création des exécutables
# add_executable(test_robot_client robot/rclient.cpp)
add_executable(robot_server robot/rserver.cpp)

# add_executable(test_server mainServer.cpp)
# add_executable(idefix_server mainIdefixServer.cpp)
# add_executable(homography homography.cpp)

# Lien avec les bibliothèques nécessaires
target_link_libraries(robot_server ${OpenCV_LIBS})
# target_link_libraries(test_server ${OpenCV_LIBS})
# target_link_libraries(idefix_server ${OpenCV_LIBS})
# target_link_libraries(homography ${OpenCV_LIBS})

if (OPENCV_FOUND)
  add_executable(client_camera mainClient.cpp)
  target_link_libraries(client_camera ${OpenCV_LIBS})
endif()