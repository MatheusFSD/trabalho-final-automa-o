import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from poi_interfaces.msg import PoiArray
from poi_interfaces.srv import CollectPoi
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

QOS_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PoiCollector(Node):

    def __init__(self):
        super().__init__('poi_collector')
        self.declare_parameter('collect_radius', 0.30)
        self.declare_parameter('switch_margin', 0.20)
        self.declare_parameter('ignore_time', 20.0)

        self.pois = {}
        self.ignorados = {}
        self.alvo = None
        self.goal_handle = None
        self.goal_id = 0
        self.coletando = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoiArray, '/poi/active', self.pois_callback, QOS_LATCHED)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cli_coletar = self.create_client(CollectPoi, '/poi/collect')
        self.pub_alvo = self.create_publisher(Marker, '/poi/target_marker', 10)
        self.create_timer(0.2, self.loop)
        self.get_logger().info('Coletor de POIs iniciado')

    def pois_callback(self, msg):
        self.pois = {p.id: (p.position.x, p.position.y) for p in msg.pois}

    def posicao_robo(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(),
                                                timeout=Duration(seconds=0.1))
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def distancia(self, poi_id, robo):
        x, y = self.pois[poi_id]
        return math.hypot(x - robo[0], y - robo[1])

    def mais_proximo(self, robo):
        agora = self.get_clock().now().nanoseconds
        self.ignorados = {i: t for i, t in self.ignorados.items() if t > agora}
        candidatos = [i for i in self.pois if i not in self.ignorados]
        if not candidatos:
            return None
        return min(candidatos, key=lambda i: self.distancia(i, robo))

    def loop(self):
        robo = self.posicao_robo()
        if robo is None or not self.nav.server_is_ready() or self.coletando:
            return

        if self.alvo is not None and self.alvo not in self.pois:
            self.alvo = None

        if self.alvo is not None and \
                self.distancia(self.alvo, robo) <= self.get_parameter('collect_radius').value:
            self.coletar(self.alvo)
            return

        proximo = self.mais_proximo(robo)
        if proximo is None:
            if self.alvo is None and self.goal_handle is not None:
                self.cancelar()
            self.desenhar_alvo(robo)
            return

        if self.alvo is None:
            self.get_logger().info(f'Indo para o POI {proximo} '
                                   f'({self.distancia(proximo, robo):.2f} m)')
            self.enviar(proximo, robo)
        elif proximo != self.alvo:
            d_novo = self.distancia(proximo, robo)
            d_alvo = self.distancia(self.alvo, robo)
            # margem pra nao ficar trocando de alvo quando as distancias sao parecidas
            if d_novo + self.get_parameter('switch_margin').value < d_alvo:
                self.get_logger().info(f'POI {proximo} ({d_novo:.2f} m) mais perto que o '
                                       f'POI {self.alvo} ({d_alvo:.2f} m), trocando de alvo')
                self.enviar(proximo, robo)
        self.desenhar_alvo(robo)

    def enviar(self, poi_id, robo):
        x, y = self.pois[poi_id]
        yaw = math.atan2(y - robo[1], x - robo[0])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.goal_id += 1
        goal_id = self.goal_id
        self.alvo = poi_id
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f: self.goal_aceito(f, goal_id, poi_id))

    def goal_aceito(self, future, goal_id, poi_id):
        handle = future.result()
        if goal_id != self.goal_id:
            return
        if not handle.accepted:
            self.get_logger().warn(f'Nav2 recusou o POI {poi_id}')
            self.alvo = None
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.goal_terminou(f, goal_id, poi_id))

    def goal_terminou(self, future, goal_id, poi_id):
        # resultado de um goal antigo, que ja foi substituido
        if goal_id != self.goal_id:
            return
        self.goal_handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED and poi_id in self.pois and not self.coletando:
            self.coletar(poi_id)
        elif status == GoalStatus.STATUS_ABORTED:
            tempo = self.get_parameter('ignore_time').value
            self.get_logger().warn(f'Nav2 nao chegou no POI {poi_id}, ignorando por {tempo:.0f} s')
            self.ignorados[poi_id] = (self.get_clock().now() + Duration(seconds=tempo)).nanoseconds
            if self.alvo == poi_id:
                self.alvo = None

    def cancelar(self):
        self.goal_id += 1
        self.goal_handle.cancel_goal_async()
        self.goal_handle = None

    def coletar(self, poi_id):
        if not self.cli_coletar.service_is_ready():
            return
        self.coletando = True
        req = CollectPoi.Request()
        req.id = poi_id
        self.cli_coletar.call_async(req).add_done_callback(
            lambda f: self.coletado(f, poi_id))

    def coletado(self, future, poi_id):
        self.coletando = False
        if future.result() is not None and future.result().success:
            self.get_logger().info(f'POI {poi_id} coletado')
        self.pois.pop(poi_id, None)
        if self.alvo == poi_id:
            self.alvo = None
        robo = self.posicao_robo()
        if robo is not None and self.mais_proximo(robo) is None and self.goal_handle is not None:
            self.cancelar()

    def desenhar_alvo(self, robo):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'alvo'
        if self.alvo is None or self.alvo not in self.pois:
            m.action = Marker.DELETE
        else:
            x, y = self.pois[self.alvo]
            m.type = Marker.LINE_STRIP
            m.pose.orientation.w = 1.0
            m.scale.x = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.1, 0.9
            m.points = [Point(x=robo[0], y=robo[1], z=0.1), Point(x=x, y=y, z=0.1)]
        self.pub_alvo.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = PoiCollector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
