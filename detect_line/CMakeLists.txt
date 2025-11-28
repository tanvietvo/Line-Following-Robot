cmake_minimum_required(VERSION 3.10)
project(detect_line)
set(OpenCV_DIR "/../built-opencv/opencv-host-install/lib/cmake/opencv4") #tro toi thu vien luc nay vua build
find_package(OpenCV REQUIRED)
add_executable(detect_line main.cpp)
#set(OpenCV_INCLUDE_DIRS "/../built-opencv/opencv-host-install/include/opencv4") #tro toi thu vien luc nay vua build
target_include_directories(detect_line PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(detect_line ${OpenCV_LIBS})
