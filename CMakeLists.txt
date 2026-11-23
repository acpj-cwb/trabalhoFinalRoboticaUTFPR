cmake_minimum_required(VERSION 3.8)
project(WorldAntonio)

# Exige o padrão C++17 para todos os executáveis do pacote
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Localiza as dependências do ROS 2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# =========================================================================
# EXECUTÁVEL 1: Nó Explorador Autônomo (explorer_node)
# =========================================================================
add_executable(explorer_node src/explorer_node.cpp)

ament_target_dependencies(explorer_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# =========================================================================
# EXECUTÁVEL 2: Nó Conversor de Mapa TXT -> PGM/YAML (map_converter_node)
# =========================================================================
add_executable(map_converter_node src/map_converter_node.cpp)

ament_target_dependencies(map_converter_node
  rclcpp
)

# =========================================================================
# EXECUTÁVEL 3: Nó Navegador por Lista de Coordenadas (waypoint_navigator_node)
# =========================================================================
add_executable(waypoint_navigator_node src/waypoint_navigator_node.cpp)

ament_target_dependencies(waypoint_navigator_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# =========================================================================
# INSTALAÇÃO DOS EXECUTÁVEIS NO WORKSPACE
# =========================================================================
install(TARGETS
  explorer_node
  map_converter_node
  waypoint_navigator_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()