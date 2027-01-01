include(GenerateExportHeader)
add_library(toppra STATIC
  toppra/algorithm.cpp toppra/algorithm/toppra.cpp
  toppra/solver.cpp toppra/solver/seidel.cpp
  toppra/geometric_path.cpp toppra/geometric_path/piecewise_poly_path.cpp
  toppra/constraint.cpp toppra/constraint/linear_joint_velocity.cpp
  toppra/constraint/linear_joint_acceleration.cpp)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/toppra)
generate_export_header(toppra EXPORT_FILE_NAME toppra/export.hpp)
target_include_directories(toppra SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(toppra PUBLIC Eigen3::Eigen)
target_compile_options(toppra PRIVATE -O2)
install(FILES LICENSE NOTICE DESTINATION share/grain_excavator_sim/third_party/toppra)
