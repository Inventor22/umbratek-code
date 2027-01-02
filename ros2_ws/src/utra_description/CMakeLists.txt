cmake_minimum_required(VERSION 3.18)
project(utra_description)
find_package(ament_cmake REQUIRED)

# Install the same models as the jog panel, not a second copy in source control.
set(models "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/model")
set(share "share/${PROJECT_NAME}")
foreach(model utra6_1000 cart)
  install(DIRECTORY "${models}/${model}/meshes/" DESTINATION ${share}/meshes/${model})
  install(FILES "${models}/${model}/SOURCE.txt" DESTINATION ${share}/meshes/${model})
endforeach()
install(FILES "${models}/utra6_1000/LICENSE" DESTINATION ${share}/meshes/utra6_1000)

set(cart "${models}/cart/utra_cart.urdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${cart}")
file(READ "${cart}" cart_xml)
string(REPLACE "filename=\"meshes/" "filename=\"package://utra_description/meshes/cart/"
       cart_xml "${cart_xml}")
file(CONFIGURE OUTPUT utra_cart.urdf CONTENT "${cart_xml}" @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/utra_cart.urdf" DESTINATION ${share}/urdf)
install(DIRECTORY urdf launch rviz DESTINATION ${share})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(description test/test_description.py)
endif()
ament_package()
