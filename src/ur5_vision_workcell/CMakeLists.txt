cmake_minimum_required(VERSION 3.8)
project(ur5_vision_workcell)

find_package(ament_cmake REQUIRED)

# 纯资源包：安装 urdf/world/meshes/models/scripts 到 share/
# 注意：meshes/ 由 scripts/gen_assets.py 生成，构建前先运行它
install(DIRECTORY
    urdf world meshes models scripts materials
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
