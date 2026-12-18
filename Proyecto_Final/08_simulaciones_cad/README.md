# 08 - Simulaciones, MoveIt 2 y referencias CAD

## Configuración incluida en el proyecto

- **MoveIt 2 para PhantomX Pincher X100:** [`../src/pincher_moveit_config/`](../src/pincher_moveit_config/) (`phantomx_pincher.srdf`, `joint_limits.yaml`, `kinematics.yaml`, `ompl_planning.yaml`, `moveit_controllers.yaml` y `moveit.launch.py`).

## Modelo URDF/Xacro y mallas STL (Laboratorio No. 05)

El paquete **`pincher_description`** (`robot.xacro`, las 8 mallas STL `px100_*.stl` y la escena `pincher.rviz`) se carga desde el underlay base documentado en el [Laboratorio No. 05](https://github.com/labsir-un/Robotica_2026-II_Grupo_7B_Gomez_Osorio) y en [`Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical`](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical).

## Archivos CAD complementarios

Este directorio queda reservado para modelos CAD adicionales (`.step`, `.stl`, `.3mf`) de las mordazas conformantes y del *fixture* de inserción para tubería PVC de 1/2".
