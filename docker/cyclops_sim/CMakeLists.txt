cmake_minimum_required(VERSION 3.0.2)
project(cyclops_sim)
# scale_truck_control exports an executable named like its 'library', so only its
# generated message headers are used (devel/include), not find_package().
find_package(catkin REQUIRED COMPONENTS roscpp std_msgs sensor_msgs)
catkin_package()
include_directories(${catkin_INCLUDE_DIRS} ${CATKIN_DEVEL_PREFIX}/include ${CMAKE_CURRENT_BINARY_DIR})
set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../scale_truck_control/etc/OpenCR)
foreach(T LV FV1 FV2)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/fw_${T}.h
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/extract_firmware.sh ${FW_DIR}/${T}/${T}.ino ${CMAKE_CURRENT_BINARY_DIR}/fw_${T}.h
    DEPENDS ${FW_DIR}/${T}/${T}.ino)
  add_executable(ocr_${T} src/ocr_emulator.cpp ${CMAKE_CURRENT_BINARY_DIR}/fw_${T}.h)
  target_compile_definitions(ocr_${T} PRIVATE FW_HEADER="fw_${T}.h")
  target_link_libraries(ocr_${T} ${catkin_LIBRARIES})
  add_dependencies(ocr_${T} scale_truck_control_generate_messages_cpp)
endforeach()
add_executable(control_center src/control_center.cpp)
target_compile_definitions(control_center PRIVATE ZMQ_BUILD_DRAFT_API=1)
target_link_libraries(control_center ${catkin_LIBRARIES} zmq)
catkin_install_python(PROGRAMS scripts/world_sim.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
