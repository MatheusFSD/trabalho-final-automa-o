import math
import random
import subprocess
import threading
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from poi_interfaces.msg import Poi, PoiArray
from poi_interfaces.srv import CollectPoi
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

QOS_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

# disco no chao + esfera no alto, sem colisao e fora da altura do lidar
POI_SDF = """<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='{nome}'>
    <static>true</static>
    <pose>{x} {y} 0 0 0 0</pose>
    <link name='link'>
      <visual name='disco'>
        <pose>0 0 0.003 0 0 0</pose>
        <geometry><cylinder><radius>0.15</radius><length>0.006</length></cylinder></geometry>
        <material><ambient>0.1 0.8 0.2 1</ambient><diffuse>0.1 0.9 0.2 1</diffuse>
          <emissive>0.0 0.5 0.1 1</emissive></material>
      </visual>
      <visual name='esfera'>
        <pose>0 0 0.45 0 0 0</pose>
        <geometry><sphere><radius>0.07</radius></sphere></geometry>
        <material><ambient>1 0.8 0 1</ambient><diffuse>1 0.85 0 1</diffuse>
          <emissive>0.8 0.6 0 1</emissive></material>
      </visual>
    </link>
  </model>
</sdf>"""


def inflar(obstaculo, raio):
    h, w = obstaculo.shape
    borda = np.pad(obstaculo, raio, constant_values=True)
    saida = obstaculo.copy()
    for dy in range(-raio, raio + 1):
        for dx in range(-raio, raio + 1):
            if dx * dx + dy * dy <= raio * raio:
                saida |= borda[raio + dy:raio + dy + h, raio + dx:raio + dx + w]
    return saida


def alcancaveis(livre, inicio):
    h, w = livre.shape
    visitado = np.zeros_like(livre)
    if not livre[inicio]:
        return visitado
    fila = deque([inicio])
    visitado[inicio] = True
    while fila:
        r, c = fila.popleft()
        for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= nr < h and 0 <= nc < w and livre[nr, nc] and not visitado[nr, nc]:
                visitado[nr, nc] = True
                fila.append((nr, nc))
    return visitado


class PoiSpawner(Node):

    def __init__(self):
        super().__init__('poi_spawner')
        self.declare_parameter('spawn_period', 15.0)
        self.declare_parameter('obstacle_clearance', 0.30)
        self.declare_parameter('robot_radius', 0.22)
        self.declare_parameter('min_poi_distance', 0.60)
        self.declare_parameter('min_robot_distance', 0.50)

        self.mapa = None
        self.candidatas = None
        self.passaveis = None
        self.robo = None
        self.pois = {}
        self.proximo_id = 1
        self.coletados = 0
        self.timer = None

        self.create_subscription(OccupancyGrid, '/map', self.mapa_callback, QOS_LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.pose_callback, QOS_LATCHED)
        self.pub_pois = self.create_publisher(PoiArray, '/poi/active', QOS_LATCHED)
        self.pub_markers = self.create_publisher(MarkerArray, '/poi/markers', QOS_LATCHED)
        self.create_service(CollectPoi, '/poi/collect', self.coletar_callback)
        self.get_logger().info('Gerador de POIs iniciado, aguardando o mapa')

    def pose_callback(self, msg):
        self.robo = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def mapa_callback(self, msg):
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        obstaculo = (grid < 0) | (grid >= 50)
        folga = self.get_parameter('obstacle_clearance').value
        raio_robo = self.get_parameter('robot_radius').value
        self.candidatas = ~inflar(obstaculo, math.ceil(folga / info.resolution))
        self.passaveis = ~inflar(obstaculo, math.ceil(raio_robo / info.resolution))
        self.mapa = info
        self.get_logger().info(f'Mapa recebido, {self.candidatas.sum()} celulas validas')

        # com use_sim_time o relogio so fica valido depois do /clock, entao o timer
        # e criado aqui e nao no __init__
        if self.timer is None:
            self.timer = self.create_timer(self.get_parameter('spawn_period').value,
                                           self.criar_poi)
            self.criar_poi()

    def celula(self, x, y):
        col = int((x - self.mapa.origin.position.x) / self.mapa.resolution)
        lin = int((y - self.mapa.origin.position.y) / self.mapa.resolution)
        if 0 <= lin < self.mapa.height and 0 <= col < self.mapa.width:
            return lin, col
        return None

    def posicao(self, lin, col):
        x = self.mapa.origin.position.x + (col + 0.5) * self.mapa.resolution
        y = self.mapa.origin.position.y + (lin + 0.5) * self.mapa.resolution
        return x, y

    def celulas_validas(self):
        validas = self.candidatas
        inicio = self.celula(*self.robo) if self.robo else None
        if inicio is not None:
            if not self.passaveis[inicio]:
                lins, cols = np.nonzero(self.passaveis)
                k = np.argmin((lins - inicio[0]) ** 2 + (cols - inicio[1]) ** 2)
                inicio = (lins[k], cols[k])
            validas = validas & alcancaveis(self.passaveis, inicio)
        return np.nonzero(validas)

    def criar_poi(self):
        lins, cols = self.celulas_validas()
        if len(lins) == 0:
            self.get_logger().warn('Nenhuma celula valida para criar POI')
            return

        dist_poi = self.get_parameter('min_poi_distance').value
        dist_robo = self.get_parameter('min_robot_distance').value
        for _ in range(200):
            k = random.randrange(len(lins))
            x, y = self.posicao(lins[k], cols[k])
            perto_robo = self.robo and math.hypot(x - self.robo[0], y - self.robo[1]) < dist_robo
            perto_poi = any(math.hypot(x - p.position.x, y - p.position.y) < dist_poi
                            for p in self.pois.values())
            if not perto_robo and not perto_poi:
                break
        else:
            self.get_logger().warn('Nao achei posicao longe dos outros POIs')
            return

        poi = Poi()
        poi.id = self.proximo_id
        poi.position.x = x
        poi.position.y = y
        poi.created = self.get_clock().now().to_msg()
        self.pois[poi.id] = poi
        self.proximo_id += 1

        self.get_logger().info(f'Novo POI {poi.id} em ({x:.2f}, {y:.2f}), ativos: {len(self.pois)}')
        sdf = POI_SDF.format(nome=f'poi_{poi.id}', x=x, y=y).replace('"', '\\"').replace('\n', ' ')
        self.gazebo('create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}"')
        self.publicar()

    def coletar_callback(self, request, response):
        poi = self.pois.pop(request.id, None)
        response.success = poi is not None
        if poi is None:
            response.message = f'POI {request.id} nao esta ativo'
            return response
        self.coletados += 1
        self.get_logger().info(f'POI {poi.id} coletado! Total: {self.coletados}, ativos: {len(self.pois)}')
        self.gazebo('remove', 'gz.msgs.Entity', f'name: "poi_{poi.id}" type: MODEL')
        self.publicar()
        return response

    def gazebo(self, servico, tipo, req):
        cmd = ['gz', 'service', '-s', f'/world/default/{servico}', '--reqtype', tipo,
               '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req]
        threading.Thread(target=subprocess.run, args=(cmd,),
                         kwargs={'capture_output': True}, daemon=True).start()

    def publicar(self):
        msg = PoiArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pois = list(self.pois.values())
        msg.collected_count = self.coletados
        self.pub_pois.publish(msg)

        markers = MarkerArray()
        limpar = Marker()
        limpar.action = Marker.DELETEALL
        markers.markers.append(limpar)
        for poi in msg.pois:
            markers.markers.append(self.marker(msg.header, 'poi', poi.id, Marker.CYLINDER,
                                               poi.position.x, poi.position.y, 0.05,
                                               (0.1, 0.9, 0.2), 0.3))
            texto = self.marker(msg.header, 'poi_texto', poi.id, Marker.TEXT_VIEW_FACING,
                                poi.position.x, poi.position.y, 0.35, (1.0, 1.0, 1.0), 0.18)
            texto.text = f'POI {poi.id}'
            markers.markers.append(texto)
        placar = self.marker(msg.header, 'placar', 0, Marker.TEXT_VIEW_FACING,
                             0.0, 2.35, 0.5, (1.0, 0.85, 0.0), 0.3)
        placar.text = f'Coletados: {self.coletados} | Ativos: {len(self.pois)}'
        markers.markers.append(placar)
        self.pub_markers.publish(markers)

    def marker(self, header, ns, id, tipo, x, y, z, cor, tamanho):
        m = Marker()
        m.header = header
        m.ns = ns
        m.id = id
        m.type = tipo
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = tamanho
        m.scale.z = 0.1 if tipo == Marker.CYLINDER else tamanho
        m.color.r, m.color.g, m.color.b = cor
        m.color.a = 0.9
        return m


def main(args=None):
    rclpy.init(args=args)
    node = PoiSpawner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
