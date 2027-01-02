cmake_minimum_required(VERSION 3.18)
project(utra_moveit_brain)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
set(node_dir lib/${PROJECT_NAME})
install(PROGRAMS src/utra_moveit_brain_node.py DESTINATION ${node_dir} RENAME utra_moveit_brain_node)

# Private to the node: use the spine's actual wire checks and continuous collision model.
set(spine "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts")
install(FILES src/moveit_planner.py "${spine}/brain_protocol.py" "${spine}/loopback_http.py"
              "${spine}/utra_model.py" DESTINATION ${node_dir})
install(FILES "${spine}/model/utra6_1000/utra6_1000_robot.urdf" "${spine}/model/utra6_1000/collision.json"
        DESTINATION ${node_dir}/model/utra6_1000)
install(FILES "${spine}/model/cart/utra_cart.urdf" DESTINATION ${node_dir}/model/cart)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(brain test/test_brain.py TIMEOUT 150
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST UTRA_TEST_BRAIN_PORT=18770
        UTRA_TEST_HOST=127.0.0.96 UTRA_TEST_HTTP_PORT=18765 UTRA_TEST_TWIN=0
        UTRA_TEST_LOGS=${CMAKE_CURRENT_BINARY_DIR}/panel)
endif()
ament_package()
