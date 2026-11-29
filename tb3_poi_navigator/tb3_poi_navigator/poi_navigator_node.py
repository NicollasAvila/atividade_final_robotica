import math
import random

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from nav2_simple_commander.robot_navigator import BasicNavigator
import tf2_ros


class PoiNavigator(Node):
    def __init__(self):
        super().__init__('poi_navigator')

        self.intervalo_spawn = 15.0
        self.raio_coleta = 0.35
        self.margem_obstaculo = 0.45

        self.celulas_livres = []
        self.pois = []
        self.proximo_id = 1
        self.alvo_atual = None
        self.coletados = 0
        self.pose_amcl = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, qos_latched
        )
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, qos_latched
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/poi_markers', 10)

        self.get_logger().info('Nó PoiNavigator iniciado.')

    def map_callback(self, msg):
        if self.celulas_livres:
            return

        largura = msg.info.width
        altura = msg.info.height
        res = msg.info.resolution
        origem_x = msg.info.origin.position.x
        origem_y = msg.info.origin.position.y
        dados = msg.data

        raio_celulas = int(math.ceil(self.margem_obstaculo / res))
        validas = []

        for lin in range(raio_celulas, altura - raio_celulas):
            for col in range(raio_celulas, largura - raio_celulas):
                if dados[lin * largura + col] != 0:
                    continue

                segura = True
                for dy in range(-raio_celulas, raio_celulas + 1):
                    for dx in range(-raio_celulas, raio_celulas + 1):
                        if dados[(lin + dy) * largura + (col + dx)] != 0:
                            segura = False
                            break
                    if not segura:
                        break

                if segura:
                    x = origem_x + (col + 0.5) * res
                    y = origem_y + (lin + 0.5) * res
                    validas.append((x, y))

        self.celulas_livres = validas
        self.get_logger().info(f'Mapa processado: {len(self.celulas_livres)} posicoes livres.')

    def amcl_callback(self, msg):
        p = msg.pose.pose.position
        self.pose_amcl = (p.x, p.y)

    def obter_posicao_robo(self):
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return (trans.transform.translation.x, trans.transform.translation.y)
        except tf2_ros.TransformException:
            return self.pose_amcl

    def gerar_poi(self):
        if not self.celulas_livres:
            return None

        pos_robo = self.obter_posicao_robo()

        for _ in range(100):
            x, y = random.choice(self.celulas_livres)
            if pos_robo is not None and math.hypot(x - pos_robo[0], y - pos_robo[1]) < 0.7:
                continue
            poi = {'id': self.proximo_id, 'x': x, 'y': y}
            self.proximo_id += 1
            self.pois.append(poi)
            self.get_logger().info(
                f'Novo POI #{poi["id"]} gerado em ({x:.2f}, {y:.2f}) | Ativos: {len(self.pois)}'
            )
            self.publicar_marcadores()
            return poi

        return None

    def selecionar_mais_proximo(self, robo_x, robo_y):
        if not self.pois:
            return None

        mais_proximo = None
        menor_dist = float('inf')

        for poi in self.pois:
            dist = math.hypot(poi['x'] - robo_x, poi['y'] - robo_y)
            if dist < menor_dist:
                menor_dist = dist
                mais_proximo = poi

        return mais_proximo

    def publicar_marcadores(self):
        array = MarkerArray()

        limpar = Marker()
        limpar.header.frame_id = 'map'
        limpar.action = Marker.DELETEALL
        array.markers.append(limpar)

        agora = self.get_clock().now().to_msg()

        for poi in self.pois:
            eh_alvo = self.alvo_atual is not None and poi['id'] == self.alvo_atual['id']

            esfera = Marker()
            esfera.header.frame_id = 'map'
            esfera.header.stamp = agora
            esfera.ns = 'pois'
            esfera.id = poi['id']
            esfera.type = Marker.SPHERE
            esfera.action = Marker.ADD
            esfera.pose.position.x = poi['x']
            esfera.pose.position.y = poi['y']
            esfera.pose.position.z = 0.2
            esfera.pose.orientation.w = 1.0
            esfera.scale.x = 0.25
            esfera.scale.y = 0.25
            esfera.scale.z = 0.25
            esfera.color.a = 1.0
            if eh_alvo:
                esfera.color.r = 0.0
                esfera.color.g = 1.0
                esfera.color.b = 0.0
            else:
                esfera.color.r = 1.0
                esfera.color.g = 0.6
                esfera.color.b = 0.0
            array.markers.append(esfera)

            texto = Marker()
            texto.header.frame_id = 'map'
            texto.header.stamp = agora
            texto.ns = 'textos'
            texto.id = poi['id']
            texto.type = Marker.TEXT_VIEW_FACING
            texto.action = Marker.ADD
            texto.pose.position.x = poi['x']
            texto.pose.position.y = poi['y']
            texto.pose.position.z = 0.45
            texto.pose.orientation.w = 1.0
            texto.scale.z = 0.18
            texto.color.r = 1.0
            texto.color.g = 1.0
            texto.color.b = 1.0
            texto.color.a = 1.0
            texto.text = f'POI {poi["id"]}'
            array.markers.append(texto)

        self.marker_pub.publish(array)


def criar_pose(node, x, y):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0
    return pose


def main(args=None):
    rclpy.init(args=args)

    node = PoiNavigator()
    navigator = BasicNavigator()
    navigator.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    pose_inicial = criar_pose(node, -2.0, -0.5)
    navigator.setInitialPose(pose_inicial)
    node.get_logger().info('Aguardando Nav2 ativar...')
    navigator.waitUntilNav2Active()
    node.get_logger().info('Nav2 ativo!')

    while rclpy.ok() and (not node.celulas_livres or node.obter_posicao_robo() is None):
        rclpy.spin_once(node, timeout_sec=0.1)

    node.gerar_poi()
    node.gerar_poi()
    ultimo_spawn = node.get_clock().now().nanoseconds / 1e9

    try:
        while rclpy.ok():
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.01)

            agora = node.get_clock().now().nanoseconds / 1e9
            if agora - ultimo_spawn >= node.intervalo_spawn:
                node.gerar_poi()
                ultimo_spawn = agora

            pos_robo = node.obter_posicao_robo()
            if pos_robo is None or not node.pois:
                continue

            rx, ry = pos_robo

            # Verifica se o robô alcançou o raio de algum POI ativo
            for poi in list(node.pois):
                dist = math.hypot(poi['x'] - rx, poi['y'] - ry)
                if dist <= node.raio_coleta:
                    node.pois.remove(poi)
                    node.coletados += 1
                    node.get_logger().info(
                        f'POI #{poi["id"]} COLETADO! Total coletados: {node.coletados} | Restantes: {len(node.pois)}'
                    )
                    if node.alvo_atual is not None and node.alvo_atual['id'] == poi['id']:
                        navigator.cancelTask()
                        node.alvo_atual = None
                    node.publicar_marcadores()

            # Seleciona o POI mais próximo e atualiza a rota se necessário
            mais_proximo = node.selecionar_mais_proximo(rx, ry)
            if mais_proximo is not None:
                trocar_alvo = (
                    node.alvo_atual is None
                    or mais_proximo['id'] != node.alvo_atual['id']
                    or navigator.isTaskComplete()
                )
                if trocar_alvo:
                    node.alvo_atual = mais_proximo
                    dist = math.hypot(mais_proximo['x'] - rx, mais_proximo['y'] - ry)
                    node.get_logger().info(
                        f'Navegando para POI #{mais_proximo["id"]} em ({mais_proximo["x"]:.2f}, {mais_proximo["y"]:.2f}) | Dist: {dist:.2f}m'
                    )
                    navigator.goToPose(criar_pose(node, mais_proximo['x'], mais_proximo['y']))
                    node.publicar_marcadores()

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
