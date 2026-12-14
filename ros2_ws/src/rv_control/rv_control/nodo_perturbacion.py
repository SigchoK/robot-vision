import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class NodoPerturbacion(Node):
    """Inyector de ruido gaussiano u oclusión temporal para pruebas de robustez (Hito 3).

    Se ejecuta únicamente durante las corridas de estrés y remapea /camera/image_raw
    hacia /camera/image_perturbada sin modificar nodo_percepcion.
    """

    def __init__(self):
        super().__init__('nodo_perturbacion')
        self.declare_parameter('sigma_ruido', 0.0)
        self.declare_parameter('oclusion_inicio_s', -1.0)
        self.declare_parameter('oclusion_duracion_s', 0.0)
        self.declare_parameter('semilla', 42)

        self.sigma = float(self.get_parameter('sigma_ruido').value)
        self.ocl_ini = float(self.get_parameter('oclusion_inicio_s').value)
        self.ocl_dur = float(self.get_parameter('oclusion_duracion_s').value)
        semilla = int(self.get_parameter('semilla').value)

        self.rng = np.random.default_rng(semilla)
        self.t0 = time.perf_counter()
        self.ocl_log = False

        self.sub = self.create_subscription(Image, '/camera/image_raw', self._cb, 10)
        self.pub = self.create_publisher(Image, '/camera/image_perturbada', 10)
        self.get_logger().info(
            f'nodo_perturbacion activo (sigma={self.sigma}, '
            f'oclusion=[{self.ocl_ini}s, +{self.ocl_dur}s])'
        )

    def _cb(self, msg: Image):
        t = time.perf_counter() - self.t0
        out = Image()
        out.header = msg.header
        out.height = msg.height
        out.width = msg.width
        out.encoding = msg.encoding
        out.is_bigendian = msg.is_bigendian
        out.step = msg.step

        en_oclusion = (
            self.ocl_ini >= 0.0
            and self.ocl_dur > 0.0
            and self.ocl_ini <= t <= (self.ocl_ini + self.ocl_dur)
        )

        if en_oclusion:
            if not self.ocl_log:
                self.get_logger().info(f'Inyectando oclusión visual ({self.ocl_dur:.2f} s)...')
                self.ocl_log = True
            out.data = bytes(len(msg.data))
        elif self.sigma > 0.0:
            arr = np.frombuffer(msg.data, dtype=np.uint8).astype(np.int16)
            ruido = self.rng.normal(0.0, self.sigma, arr.shape).astype(np.int16)
            out.data = np.clip(arr + ruido, 0, 255).astype(np.uint8).tobytes()
        else:
            out.data = msg.data

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoPerturbacion()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()