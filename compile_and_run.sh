#!/bin/bash

# 1. Configurar variables de entorno de ROS 2 Humble
source /opt/ros/humble/setup.bash 
export TURTLEBOT3_MODEL=burger 
export ROS_DOMAIN_ID=30 

# 2. Ir a la raíz del workspace y compilar el paquete específico
cd ~/Escritorio/ROB
colcon build --packages-select package_bug2 

# 3. Cargar la instalación local recién compilada
source install/setup.bash 

# 4. Ejecutar el nodo bug2
echo "🚀 Iniciando el nodo bug2..."
ros2 run package_bug2 bug2 