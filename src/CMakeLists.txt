set(APP_NAME kalman)

# create an executable
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${KALMAN_BINARY_DIR})
add_executable(controller controller.cpp)
# add_executable(simviz simviz.cpp)

# and link the library against the executable
target_link_libraries(controller ${KALMAN_COMMON_LIBRARIES})
# target_link_libraries(simviz ${KALMAN_COMMON_LIBRARIES})
