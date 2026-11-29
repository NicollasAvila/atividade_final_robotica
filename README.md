# Trabalho Final — Navegação Autônoma com Coleta Dinâmica de POIs

**Vídeo de demonstração:** https://youtu.be/3YBeCMTWDvo

Pacote ROS 2 (`tb3_poi_navigator`) em Python utilizando `rclpy` e `nav2_simple_commander` (`BasicNavigator`) para navegação autônoma do TurtleBot3 Waffle no Gazebo Sim (`turtlebot3_world`).

## Funcionamento
1. Lê o mapa (`/map`) e identifica as células livres longe de obstáculos (`margem_obstaculo = 0.45 m`).
2. Gera automaticamente um novo Ponto de Interesse (POI) aleatório a cada **15 segundos** e publica os marcadores em `/poi_markers` (`visualization_msgs/MarkerArray`).
3. Monitora continuamente a posição do robô (`map -> base_footprint` via TF2 ou `/amcl_pose`), calcula a distância euclidiana (`math.hypot`) até todos os POIs ativos e envia o mais próximo ao Nav2 (`goToPose`).
4. Caso um novo POI surja mais próximo que o alvo atual, troca o objetivo imediatamente.
5. Ao entrar no raio de coleta (`0.35 m`), remove o POI da lista ativa e segue para o próximo mais próximo.

## Como Compilar

```bash
cd ~/ros2_ws
colcon build --packages-select tb3_poi_navigator --symlink-install
source ~/ros2_ws/install/setup.bash
```

## Como Executar (3 terminais)

Em todos os terminais:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export TURTLEBOT3_MODEL=waffle
```

**Terminal 1 — Gazebo Sim:**
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Terminal 2 — Nav2 + RViz:**
```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True \
  map:=/opt/ros/jazzy/share/turtlebot3_navigation2/map/map.yaml
```
*(No RViz: **Add -> By topic -> `/poi_markers` -> MarkerArray**)*

**Terminal 3 — Nó de Navegação por POIs:**
```bash
ros2 launch tb3_poi_navigator poi_navigator.launch.py
```
