find_package(OpenCV)

if (OpenCV_FOUND) 
  add_subdirectory(recon)
  add_subdirectory(control)
endif()

add_subdirectory(robot)

