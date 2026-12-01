# Navegação autônoma com coleta de POIs - TurtleBot3

Projeto final de Tópicos Avançados em Robótica e Veículos Autônomos.

O TurtleBot3 Waffle navega no `turtlebot3_world` do Gazebo Sim usando o Nav2. A cada 15 s um novo
Ponto de Interesse (POI) é criado numa posição aleatória e livre do mapa. O robô sempre vai até o
POI mais próximo, coleta e escolhe o próximo. Se aparecer um POI mais perto durante o trajeto, ele
troca de objetivo.

Vídeo: (link do YouTube)

## Pacotes

- `poi_interfaces`: mensagens `Poi` e `PoiArray` e o serviço `CollectPoi`
- `poi_navigation`: nós `poi_spawner` e `poi_collector`, launch e configurações

O `poi_spawner` lê o `/map`, descarta as células perto de obstáculos ou desconhecidas e faz uma
busca em largura a partir da posição do robô para garantir que o POI seja alcançável. A lista de
POIs ativos é publicada em `/poi/active`, e os POIs aparecem no RViz e no Gazebo.

O `poi_collector` pega a posição do robô pelo TF (`map -> base_footprint`), calcula a distância até
cada POI e manda o mais próximo para o Nav2 (`NavigateToPose`). Quando o robô chega a 0,30 m do
POI, chama o serviço `/poi/collect`.

No `nav2_waffle.yaml` (cópia do original do `turtlebot3_navigation2`), mudei a pose inicial do AMCL
para o robô já começar localizado e aumentei o `source_timeout` do collision monitor, que parava o
robô quando a simulação ficava lenta.

## Como rodar

Ubuntu 24.04 com ROS 2 Jazzy:

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations ros-jazzy-ros-gz

cd ~/poi_ws    # pasta com o src/ deste repositório
colcon build --symlink-install
source install/setup.bash
ros2 launch poi_navigation poi_world.launch.py
```

No Windows rodei num chroot do Ubuntu 24.04 dentro do WSL, com os scripts da pasta `tools/`
(`wsl_setup.sh` instala, `wsl_run.sh` compila e abre, `wsl_stop.sh` fecha).

No meu notebook a simulação roda a uns 40% do tempo real, então o vídeo está acelerado 3x.
