
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import csv
import time
from pathlib import Path
from datetime import datetime


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


class ValidacionCinematica(Node):

    def __init__(self):
        super().__init__('validacion_cinematica')

        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10)

        self.sub = self.create_subscription(
            Odometry, '/odom',
            self.odom_callback,
            qos_profile_sensor_data)

        self.pose = None
        self.t = None

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        theta = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        self.pose = (p.x, p.y, theta)
        stamp = msg.header.stamp
        self.t = stamp.sec + stamp.nanosec * 1e-9

    def velocidad(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub.publish(cmd)

    def esperar_datos(self):
        limite = time.monotonic() + 20

        while self.pose is None or \
                self.pub.get_subscription_count() == 0:

            rclpy.spin_once(self, timeout_sec=0.1)

            if time.monotonic() > limite:
                raise RuntimeError(
                    'No hay odometria o receptor de cmd_vel')

    def prueba(self, nombre, v, w, duracion):

        self.velocidad(0, 0)

        # Estabilizar el robot antes del ensayo
        inicio = self.t
        limite = time.monotonic() + 60

        while self.t - inicio < 1.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.velocidad(0, 0)

            if time.monotonic() > limite:
                raise RuntimeError('Simulacion detenida o lenta')

        x0, y0, theta0 = self.pose
        t0 = self.t
        limite = time.monotonic() + 120

        while self.t - t0 < duracion:
            self.velocidad(v, w)
            rclpy.spin_once(self, timeout_sec=0.1)

            if time.monotonic() > limite:
                raise RuntimeError('Tiempo de ensayo agotado')

        self.velocidad(0, 0)

        x1, y1, theta1 = self.pose
        dt = self.t - t0

        # Modelo cinematico teorico
        if abs(w) < 1e-9:
            dx = v * dt * math.cos(theta0)
            dy = v * dt * math.sin(theta0)
        else:
            dx = (v/w) * (
                math.sin(theta0 + w*dt)
                - math.sin(theta0))

            dy = (v/w) * (
                math.cos(theta0)
                - math.cos(theta0 + w*dt))

        dtheta = w * dt

        # Resultados de odometria
        dx_real = x1 - x0
        dy_real = y1 - y0
        dtheta_real = normalizar(theta1 - theta0)

        distancia_teorica = math.hypot(dx, dy)
        distancia_real = math.hypot(dx_real, dy_real)

        error_pos = math.hypot(
            dx_real - dx, dy_real - dy)

        error_ang = abs(normalizar(
            dtheta_real - dtheta))

        print(f'\nPRUEBA: {nombre}')
        print(f'Tiempo simulado: {dt:.4f} s')
        print(f'Distancia teorica: {distancia_teorica:.4f} m')
        print(f'Distancia medida:  {distancia_real:.4f} m')
        print(f'Giro teorico: {dtheta:.4f} rad')
        print(f'Giro medido:  {dtheta_real:.4f} rad')
        print(f'Error posicion: {error_pos:.6f} m')
        print(f'Error angular:  {error_ang:.6f} rad')

        return [
            nombre, v, w, dt,
            distancia_teorica, distancia_real,
            dtheta, dtheta_real,
            error_pos, error_ang
        ]


def main():

    rclpy.init()
    nodo = ValidacionCinematica()

    try:
        nodo.esperar_datos()

        pruebas = [
            ('Reposo', 0.0, 0.0, 4.0),
            ('Recta', 0.1, 0.0, 4.0),
            ('Giro', 0.0, 0.5, 4.0)
        ]

        carpeta = Path(__file__).resolve().parent.parent
        carpeta = carpeta / 'resultados'
        carpeta.mkdir(exist_ok=True)

        fecha = datetime.now().strftime('%Y%m%d_%H%M%S')
        archivo = carpeta / f'validacion_gazebo_{fecha}.csv'

        with archivo.open('w', newline='') as f:

            writer = csv.writer(f)

            writer.writerow([
                'prueba', 'v', 'omega', 'tiempo_s',
                'distancia_teorica_m',
                'distancia_medida_m',
                'giro_teorico_rad',
                'giro_medido_rad',
                'error_posicion_m',
                'error_angular_rad'
            ])

            for prueba in pruebas:
                writer.writerow(nodo.prueba(*prueba))
                f.flush()

        print(f'\nResultados guardados en:\n{archivo}')

    finally:
        if rclpy.ok():
            for _ in range(5):
                nodo.velocidad(0, 0)
                time.sleep(0.05)

        nodo.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

