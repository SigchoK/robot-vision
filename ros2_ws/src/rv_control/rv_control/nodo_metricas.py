import csv
import math
import os
import statistics
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Float32MultiArray, Int8, String


class NodoMetricas(Node):
    """Evaluador estadístico aislado del lazo de navegación (RF-12, RNF-08).

    Consume /verdad/odometria únicamente para medir error real de trayectoria,
    margen respecto a líneas blancas y colisiones, sin publicar en /cmd_vel.
    """

    def __init__(self):
        super().__init__('nodo_metricas')

        self.declare_parameter('escenario', 'normal')
        self.declare_parameter('meta_vueltas', 10)
        self.declare_parameter('carpeta_salida', '/rv/resultados')

        self.declare_parameter('ancho_carril', 0.60)
        self.declare_parameter('ancho_linea', 0.025)
        self.declare_parameter('radio_eje', 1.0)
        self.declare_parameter('longitud_recta', 3.0)

        self.declare_parameter('largo_vehiculo', 0.20)
        self.declare_parameter('ancho_vehiculo', 0.165)
        self.declare_parameter('obs_x', 0.80)
        self.declare_parameter('obs_y', -1.00)
        self.declare_parameter('obs_tamano', 0.10)

        self.declare_parameter('linea_meta_x', -0.90)
        self.declare_parameter('distancia_min_vuelta', 10.0)

        self.escenario = str(self.get_parameter('escenario').value)
        self.meta_vueltas = int(self.get_parameter('meta_vueltas').value)
        self.carpeta_salida = str(self.get_parameter('carpeta_salida').value)

        self.ancho_carril = float(self.get_parameter('ancho_carril').value)
        self.ancho_linea = float(self.get_parameter('ancho_linea').value)
        self.radio_eje = float(self.get_parameter('radio_eje').value)
        self.long_recta = float(self.get_parameter('longitud_recta').value)

        self.largo_veh = float(self.get_parameter('largo_vehiculo').value)
        self.ancho_veh = float(self.get_parameter('ancho_vehiculo').value)
        self.obs_x = float(self.get_parameter('obs_x').value)
        self.obs_y = float(self.get_parameter('obs_y').value)
        self.obs_tam = float(self.get_parameter('obs_tamano').value)

        self.linea_meta_x = float(self.get_parameter('linea_meta_x').value)
        self.dist_min_vuelta = float(self.get_parameter('distancia_min_vuelta').value)

        # Límite centro-a-borde de línea (centro línea a 0.30 m - mitad vehículo 0.0825 m = 0.2175 m)
        self.lim_eje_m = (self.ancho_carril / 2.0) - (self.ancho_veh / 2.0)

        os.makedirs(self.carpeta_salida, exist_ok=True)
        sello = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.prefijo = os.path.join(self.carpeta_salida, f'{self.escenario}_{sello}')
        self.ruta_muestras = f'{self.prefijo}_muestras.csv'
        self.ruta_vueltas = f'{self.prefijo}_vueltas.csv'

        self.f_muestras = open(self.ruta_muestras, 'w', newline='', encoding='utf-8')
        self.w_muestras = csv.writer(self.f_muestras)
        self.w_muestras.writerow([
            't_s', 'vuelta', 'x', 'y', 'zona', 'error_eje_m', 'error_pct',
            'estado_fsm', 'error_vis', 'lineas_vis', 'obs_det', 'obs_dist_est',
            'obs_dist_real', 'fps_inst', 'latencia_ms', 'v_cmd', 'w_cmd',
            'fuera_pista', 'colision_obs'
        ])

        self.f_vueltas = open(self.ruta_vueltas, 'w', newline='', encoding='utf-8')
        self.w_vueltas = csv.writer(self.f_vueltas)
        self.w_vueltas.writerow([
            'vuelta', 'duracion_s', 'err_seg_cm', 'err_seg_pct',
            'err_recta_cm', 'err_curva_cm', 'max_eje_rebase_cm',
            'salidas_pista', 'colisiones', 'obs_tp_pct', 'obs_fp_pct',
            'd_disparo_real_m', 'rebase_ok', 'err_post_1m_pct',
            'fps_medio', 'fps_min', 'latencia_media_ms'
        ])

        # Estado de sensores y tópicos
        self.t0 = time.perf_counter()
        self.pose_ok = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.x_prev = None
        self.y_prev = None

        self.error_vis = 0.0
        self.lineas_vis = 0
        self.estado_fsm = 'SEGUIMIENTO'
        self.estado_prev = 'SEGUIMIENTO'
        self.obs_det = False
        self.obs_dist_est = 9.99
        self.v_cmd = 0.0
        self.w_cmd = 0.0

        self.t_img_rx = 0.0
        self.img_pendiente = False
        self.t_err_prev = 0.0
        self.fps_inst = 0.0
        self.latencia_ms = 0.0

        # Acumuladores por vuelta
        self.vuelta_actual = 1
        self.resumenes = []
        self.terminado = False
        self._iniciar_vuelta()

        # Suscripciones (solo lectura; este nodo nunca publica en /cmd_vel)
        self.create_subscription(Odometry, '/verdad/odometria', self._cb_odom, 20)
        self.create_subscription(Image, '/camera/image_raw', self._cb_img, 10)
        self.create_subscription(Float32, '/rv/error_lateral', self._cb_err, 10)
        self.create_subscription(Int8, '/rv/lineas_visibles', self._cb_lin, 10)
        self.create_subscription(Float32MultiArray, '/rv/obstaculo', self._cb_obs, 10)
        self.create_subscription(String, '/rv/estado_fsm', self._cb_estado, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cb_cmd, 10)

        self.get_logger().info(
            f'nodo_metricas iniciado | escenario={self.escenario} | '
            f'meta={self.meta_vueltas} vueltas | salida={self.carpeta_salida}'
        )

    def _iniciar_vuelta(self):
        self.t_ini_vuelta = time.perf_counter()
        self.dist_vuelta = 0.0
        self.errs_seg = []
        self.errs_recta = []
        self.errs_curva = []
        self.max_eje_rebase = 0.0
        self.salidas_vuelta = 0
        self.colisiones_vuelta = 0
        self.tp_tot = 0
        self.tp_hit = 0
        self.fp_tot = 0
        self.fp_hit = 0
        self.d_disparo_real = float('nan')
        self.hubo_evasion = False
        self.hubo_reincorp_ok = False
        self.err_post_1m = float('nan')
        self.midiendo_post = False
        self.dist_post_obs = 0.0
        self.fps_lista = []
        self.lat_lista = []

    def _cb_img(self, _msg: Image):
        self.t_img_rx = time.perf_counter()
        self.img_pendiente = True

    def _cb_err(self, msg: Float32):
        ahora = time.perf_counter()
        if self.t_err_prev > 0.0:
            dt = ahora - self.t_err_prev
            if dt > 1e-4:
                self.fps_inst = 1.0 / dt
                if self.pose_ok and self.v_cmd > 0.01:
                    self.fps_lista.append(self.fps_inst)
        self.t_err_prev = ahora
        self.error_vis = float(msg.data)

    def _cb_lin(self, msg: Int8):
        self.lineas_vis = int(msg.data)

    def _cb_obs(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.obs_det = msg.data[0] > 0.5
            self.obs_dist_est = float(msg.data[4])

    def _cb_estado(self, msg: String):
        nuevo = str(msg.data)
        if nuevo != self.estado_prev:
            if self.estado_prev == 'SEGUIMIENTO' and nuevo == 'EVASION' and self.pose_ok:
                self.hubo_evasion = True
                if math.isnan(self.d_disparo_real):
                    self.d_disparo_real = math.hypot(self.x - self.obs_x, self.y - self.obs_y)
            if self.estado_prev == 'REINCORPORACION' and nuevo == 'SEGUIMIENTO':
                self.hubo_reincorp_ok = True
            self.estado_prev = nuevo
        self.estado_fsm = nuevo

    def _cb_cmd(self, msg: Twist):
        ahora = time.perf_counter()
        self.v_cmd = float(msg.linear.x)
        self.w_cmd = float(msg.angular.z)
        if self.img_pendiente and self.t_img_rx > 0.0:
            lat = (ahora - self.t_img_rx) * 1000.0
            if 0.0 < lat < 200.0:
                self.latencia_ms = lat
                if self.pose_ok and self.v_cmd > 0.01:
                    self.lat_lista.append(lat)
            self.img_pendiente = False

    def _hay_colision_obb(self, x: float, y: float, yaw: float) -> bool:
        """Prueba exacta 2D (SAT) entre chasis rotado y caja roja alineada a ejes."""
        hl = self.largo_veh / 2.0
        hw = self.ancho_veh / 2.0
        ho = self.obs_tam / 2.0
        dx = x - self.obs_x
        dy = y - self.obs_y
        c = math.cos(yaw)
        s = math.sin(yaw)
        ac, as_ = abs(c), abs(s)

        if abs(dx) >= ho + hl * ac + hw * as_:
            return False
        if abs(dy) >= ho + hl * as_ + hw * ac:
            return False
        if abs(dx * c + dy * s) >= hl + ho * (ac + as_):
            return False
        if abs(-dx * s + dy * c) >= hw + ho * (ac + as_):
            return False
        return True

    def _cb_odom(self, msg: Odometry):
        if self.terminado:
            return

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self.x, self.y, self.yaw = x, y, yaw
        self.pose_ok = True

        # Solo registra una vez que el robot está en movimiento autónomo
        if self.v_cmd <= 0.01 and self.dist_vuelta < 0.05:
            self.x_prev, self.y_prev = x, y
            self.t_ini_vuelta = time.perf_counter()
            return

        paso = 0.0
        cruce_meta = False
        if self.x_prev is not None:
            paso = math.hypot(x - self.x_prev, y - self.y_prev)
            self.dist_vuelta += paso
            if (
                y < -0.5
                and self.x_prev < self.linea_meta_x <= x
                and self.dist_vuelta >= self.dist_min_vuelta
            ):
                cruce_meta = True

        self.x_prev, self.y_prev = x, y

        # Distancia con signo al eje del carril (pista.yaml)
        half_l = self.long_recta / 2.0
        x_clip = max(-half_l, min(half_l, x))
        dist_signo = math.hypot(x - x_clip, y) - self.radio_eje
        err_m = abs(dist_signo)
        err_pct = (err_m / self.ancho_carril) * 100.0
        zona = 'RECTA' if abs(x) <= half_l else 'CURVA'

        fuera_pista = 1 if err_m >= self.lim_eje_m else 0
        colision = 1 if self._hay_colision_obb(x, y, yaw) else 0
        obs_dist_real = math.hypot(x - self.obs_x, y - self.obs_y)

        if fuera_pista:
            self.salidas_vuelta += 1
        if colision:
            self.colisiones_vuelta += 1

        # Clasificación de error: seguimiento normal vs rebase
        if self.estado_fsm == 'SEGUIMIENTO':
            self.errs_seg.append(err_m)
            if zona == 'RECTA':
                self.errs_recta.append(err_m)
            else:
                self.errs_curva.append(err_m)
        elif self.estado_fsm in ('EVASION', 'AVANCE_REBASE'):
            self.max_eje_rebase = max(self.max_eje_rebase, err_m)

        # Medición de error a 1.0 m de recorrido tras superar la cara posterior del obstáculo (RF-10)
        if not self.midiendo_post and y < -0.5 and x > (self.obs_x + self.obs_tam / 2.0):
            self.midiendo_post = True
            self.dist_post_obs = 0.0
        elif self.midiendo_post and math.isnan(self.err_post_1m):
            self.dist_post_obs += paso
            if self.dist_post_obs >= 1.0:
                self.err_post_1m = err_pct

        # Evaluación TP / FP del detector de obstáculo (RF-06, RNF-03)
        c_yaw = math.cos(yaw)
        if y < -0.5 and c_yaw > 0.7 and (self.obs_x - 1.35) <= x <= (self.obs_x - 0.40):
            self.tp_tot += 1
            if self.obs_det:
                self.tp_hit += 1
        elif y > 0.5 or c_yaw < -0.5:
            self.fp_tot += 1
            if self.obs_det:
                self.fp_hit += 1

        t_rel = time.perf_counter() - self.t0
        self.w_muestras.writerow([
            f'{t_rel:.3f}', self.vuelta_actual, f'{x:.4f}', f'{y:.4f}', zona,
            f'{err_m:.4f}', f'{err_pct:.2f}', self.estado_fsm,
            f'{self.error_vis:.4f}', self.lineas_vis, int(self.obs_det),
            f'{self.obs_dist_est:.3f}', f'{obs_dist_real:.3f}',
            f'{self.fps_inst:.2f}', f'{self.latencia_ms:.2f}',
            f'{self.v_cmd:.3f}', f'{self.w_cmd:.3f}', fuera_pista, colision
        ])

        if cruce_meta:
            self._cerrar_vuelta()

    def _cerrar_vuelta(self):
        dur = time.perf_counter() - self.t_ini_vuelta
        err_seg_cm = (statistics.mean(self.errs_seg) * 100.0) if self.errs_seg else 0.0
        err_seg_pct = (err_seg_cm / (self.ancho_carril * 100.0)) * 100.0
        err_recta_cm = (statistics.mean(self.errs_recta) * 100.0) if self.errs_recta else 0.0
        err_curva_cm = (statistics.mean(self.errs_curva) * 100.0) if self.errs_curva else 0.0
        max_reb_cm = self.max_eje_rebase * 100.0
        tp_pct = (100.0 * self.tp_hit / self.tp_tot) if self.tp_tot > 0 else 0.0
        fp_pct = (100.0 * self.fp_hit / self.fp_tot) if self.fp_tot > 0 else 0.0
        rebase_ok = int(
            self.hubo_evasion
            and self.hubo_reincorp_ok
            and self.colisiones_vuelta == 0
            and self.salidas_vuelta == 0
        )
        fps_med = statistics.mean(self.fps_lista) if self.fps_lista else 0.0
        fps_min = min(self.fps_lista) if self.fps_lista else 0.0
        lat_med = statistics.mean(self.lat_lista) if self.lat_lista else 0.0

        fila = {
            'vuelta': self.vuelta_actual,
            'duracion_s': dur,
            'err_seg_cm': err_seg_cm,
            'err_seg_pct': err_seg_pct,
            'err_recta_cm': err_recta_cm,
            'err_curva_cm': err_curva_cm,
            'max_eje_rebase_cm': max_reb_cm,
            'salidas_pista': self.salidas_vuelta,
            'colisiones': self.colisiones_vuelta,
            'obs_tp_pct': tp_pct,
            'obs_fp_pct': fp_pct,
            'd_disparo_real_m': self.d_disparo_real,
            'rebase_ok': rebase_ok,
            'err_post_1m_pct': self.err_post_1m,
            'fps_medio': fps_med,
            'fps_min': fps_min,
            'latencia_media_ms': lat_med,
        }
        self.resumenes.append(fila)

        self.w_vueltas.writerow([
            fila['vuelta'], f'{dur:.2f}', f'{err_seg_cm:.2f}', f'{err_seg_pct:.2f}',
            f'{err_recta_cm:.2f}', f'{err_curva_cm:.2f}', f'{max_reb_cm:.2f}',
            self.salidas_vuelta, self.colisiones_vuelta, f'{tp_pct:.2f}', f'{fp_pct:.2f}',
            f'{self.d_disparo_real:.3f}', rebase_ok, f'{self.err_post_1m:.2f}',
            f'{fps_med:.2f}', f'{fps_min:.2f}', f'{lat_med:.2f}'
        ])
        self.f_vueltas.flush()
        self.f_muestras.flush()

        self.get_logger().info(
            f'[Vuelta {self.vuelta_actual}/{self.meta_vueltas}] '
            f'ErrSeg={err_seg_cm:.2f}cm ({err_seg_pct:.2f}%) | '
            f'Recta={err_recta_cm:.2f}cm Curva={err_curva_cm:.2f}cm | '
            f'MaxReb={max_reb_cm:.2f}cm | Sal={self.salidas_vuelta} Col={self.colisiones_vuelta} | '
            f'TP={tp_pct:.1f}% FP={fp_pct:.2f}% | Disp={self.d_disparo_real:.2f}m | '
            f'RebOK={rebase_ok} | FPS={fps_med:.1f} Lat={lat_med:.1f}ms'
        )

        if self.vuelta_actual >= self.meta_vueltas:
            self.terminado = True
            self._imprimir_estadistica_final()
            raise KeyboardInterrupt
        else:
            self.vuelta_actual += 1
            self._iniciar_vuelta()

    def _stats(self, clave: str):
        vals = [r[clave] for r in self.resumenes if not math.isnan(r[clave])]
        if not vals:
            return 0.0, 0.0
        med = statistics.mean(vals)
        std = statistics.stdev(vals) if len(vals) > 1 else 0.0
        return med, std

    def _imprimir_estadistica_final(self):
        n = len(self.resumenes)
        if n == 0:
            return
        es_m, es_s = self._stats('err_seg_cm')
        ep_m, ep_s = self._stats('err_seg_pct')
        er_m, er_s = self._stats('err_recta_cm')
        ec_m, ec_s = self._stats('err_curva_cm')
        mr_m, mr_s = self._stats('max_eje_rebase_cm')
        tp_m, tp_s = self._stats('obs_tp_pct')
        fp_m, fp_s = self._stats('obs_fp_pct')
        dd_m, dd_s = self._stats('d_disparo_real_m')
        p1_m, p1_s = self._stats('err_post_1m_pct')
        fps_m, fps_s = self._stats('fps_medio')
        lat_m, lat_s = self._stats('latencia_media_ms')
        reb_ok = sum(r['rebase_ok'] for r in self.resumenes)
        tot_sal = sum(r['salidas_pista'] for r in self.resumenes)
        tot_col = sum(r['colisiones'] for r in self.resumenes)

        self.get_logger().info('=' * 76)
        self.get_logger().info(f'RESUMEN ESTADÍSTICO ({self.escenario}, N={n} vueltas)')
        self.get_logger().info(f'  Error seguimiento : {es_m:.2f} ± {es_s:.2f} cm ({ep_m:.2f} ± {ep_s:.2f} % carril)')
        self.get_logger().info(f'  Recta / Curva     : {er_m:.2f} ± {er_s:.2f} cm  /  {ec_m:.2f} ± {ec_s:.2f} cm')
        self.get_logger().info(f'  Máx eje en rebase : {mr_m:.2f} ± {mr_s:.2f} cm (límite < {self.lim_eje_m*100:.2f} cm)')
        self.get_logger().info(f'  Rebases exitosos  : {reb_ok}/{n} ({100.0*reb_ok/n:.1f}%) | Salidas={tot_sal} | Colisiones={tot_col}')
        self.get_logger().info(f'  Detección obs.    : TP={tp_m:.2f} ± {tp_s:.2f}% | FP={fp_m:.2f} ± {fp_s:.2f}%')
        self.get_logger().info(f'  Disparo real T1   : {dd_m:.3f} ± {dd_s:.3f} m | Error a 1 m post-obs: {p1_m:.2f} ± {p1_s:.2f}%')
        self.get_logger().info(f'  Rendimiento       : {fps_m:.2f} ± {fps_s:.2f} FPS | Latencia={lat_m:.2f} ± {lat_s:.2f} ms')
        self.get_logger().info(f'  CSV guardados     : {self.ruta_vueltas}')
        self.get_logger().info('=' * 76)

    def cerrar_archivos(self):
        try:
            self.f_muestras.close()
            self.f_vueltas.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoMetricas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        if not nodo.terminado and nodo.resumenes:
            nodo._imprimir_estadistica_final()
    finally:
        nodo.cerrar_archivos()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()