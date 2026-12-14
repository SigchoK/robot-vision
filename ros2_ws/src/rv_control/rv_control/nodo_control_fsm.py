import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Float32MultiArray, Int8, String


class NodoControlFSM(Node):
    """Controlador PID discreto + FSM de 6 estados para seguimiento y rebase visual.

    Aislado estrictamente de /verdad/odometria y /camara_cenital/image_raw:
    consume únicamente las variables perceptivas derivadas de /camera/image_raw.
    """

    S1_SEGUIMIENTO = 'SEGUIMIENTO'
    S2_EVASION = 'EVASION'
    S3_AVANCE_REBASE = 'AVANCE_REBASE'
    S4_REINCORPORACION = 'REINCORPORACION'
    S5_RECUPERACION = 'RECUPERACION'
    S6_PARADA_SEGURA = 'PARADA_SEGURA'

    def __init__(self):
        super().__init__('nodo_control_fsm')

        # Declaración de parámetros externos (config/control.yaml)
        self.declare_parameter('kp', 1.65)
        self.declare_parameter('ki', 0.02)
        self.declare_parameter('kd', 0.18)
        self.declare_parameter('alpha_deriv', 0.35)
        self.declare_parameter('i_max', 0.30)

        self.declare_parameter('v_nom', 0.22)
        self.declare_parameter('v_min', 0.10)
        self.declare_parameter('v_rebase', 0.15)
        self.declare_parameter('kv_curva', 0.65)
        self.declare_parameter('w_max', 2.20)

        self.declare_parameter('d_disparo_obs', 0.65)
        self.declare_parameter('obs_area_disparo', 320.0)
        self.declare_parameter('n_det_evasion', 3)

        self.declare_parameter('lado_rebase', 'izq')
        self.declare_parameter('offset_rebase', 0.40)
        self.declare_parameter('rampa_offset_vel', 0.90)
        self.declare_parameter('rampa_retorno_vel', 0.55)
        self.declare_parameter('u_obs_despejado', 0.35)
        self.declare_parameter('n_libre_retorno', 6)
        self.declare_parameter('d_holgura_chasis_m', 0.38)
        self.declare_parameter('watchdog_rebase_s', 8.0)

        self.declare_parameter('err_reincorp_max', 0.10)
        self.declare_parameter('n_reincorp', 5)

        self.declare_parameter('n_perdida_lineas', 4)
        self.declare_parameter('n_recuperar_lineas', 2)
        self.declare_parameter('v_recuperacion', 0.04)
        self.declare_parameter('w_recuperacion', 0.60)
        self.declare_parameter('t_max_recuperacion', 2.0)

        self.declare_parameter('frecuencia_hz', 30.0)
        self.declare_parameter('timeout_percepcion_s', 0.5)

        self._cargar_parametros()

        # Suscripciones EXCLUSIVAS a tópicos perceptivos (nunca sensores de evaluación)
        self.sub_err = self.create_subscription(
            Float32, '/rv/error_lateral', self._cb_error, 10
        )
        self.sub_lin = self.create_subscription(
            Int8, '/rv/lineas_visibles', self._cb_lineas, 10
        )
        self.sub_obs = self.create_subscription(
            Float32MultiArray, '/rv/obstaculo', self._cb_obs, 10
        )

        # Publicadores de actuación y diagnóstico
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_estado = self.create_publisher(String, '/rv/estado_fsm', 10)

        # Variables de estado perceptivo
        self.recibido_percepcion = False
        self.t_ultima_percepcion = 0.0
        self.error_lat = 0.0
        self.ultimo_error_valido = 0.0
        self.lineas_visibles = 0
        self.obs_det = False
        self.obs_area = 0.0
        self.obs_u_norm = 0.0
        self.obs_v_bot = 0.0
        self.obs_dist = 9.99

        # Estado interno del PID y de la FSM
        self.estado = self.S1_SEGUIMIENTO
        self.r_offset = 0.0
        self.signo_rebase = 1.0 if self.lado_rebase == 'izq' else -1.0
        self.integral = 0.0
        self.deriv_filtrada = 0.0
        self.e_prev = 0.0
        self.t_prev = time.perf_counter()

        # Contadores visuales y tiempos de seguridad
        self.cnt_obs_cerca = 0
        self.cnt_obs_libre = 0
        self.cnt_reincorp = 0
        self.cnt_sin_lineas = 0
        self.cnt_con_lineas = 0
        self.dist_post_fov = 0.0
        self.t_inicio_rebase = 0.0
        self.t_inicio_recup = 0.0

        periodo = 1.0 / max(self.frecuencia_hz, 5.0)
        self.timer = self.create_timer(periodo, self._ciclo_control)
        self.get_logger().info(
            f'nodo_control_fsm iniciado (PID Kp={self.kp}, Ki={self.ki}, Kd={self.kd}, '
            f'lado_rebase={self.lado_rebase})'
        )

    def _cargar_parametros(self):
        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.alpha_d = float(self.get_parameter('alpha_deriv').value)
        self.i_max = float(self.get_parameter('i_max').value)

        self.v_nom = float(self.get_parameter('v_nom').value)
        self.v_min = float(self.get_parameter('v_min').value)
        self.v_rebase = float(self.get_parameter('v_rebase').value)
        self.kv_curva = float(self.get_parameter('kv_curva').value)
        self.w_max = float(self.get_parameter('w_max').value)

        self.d_disparo = float(self.get_parameter('d_disparo_obs').value)
        self.obs_area_disp = float(self.get_parameter('obs_area_disparo').value)
        self.n_det = int(self.get_parameter('n_det_evasion').value)

        self.lado_rebase = str(self.get_parameter('lado_rebase').value).lower()
        self.offset_rebase = float(self.get_parameter('offset_rebase').value)
        self.rampa_off = float(self.get_parameter('rampa_offset_vel').value)
        self.rampa_ret = float(self.get_parameter('rampa_retorno_vel').value)
        self.u_obs_desp = float(self.get_parameter('u_obs_despejado').value)
        self.n_libre = int(self.get_parameter('n_libre_retorno').value)
        self.d_holgura = float(self.get_parameter('d_holgura_chasis_m').value)
        self.watchdog_s = float(self.get_parameter('watchdog_rebase_s').value)

        self.err_reinc_max = float(self.get_parameter('err_reincorp_max').value)
        self.n_reinc = int(self.get_parameter('n_reincorp').value)

        self.n_perdida = int(self.get_parameter('n_perdida_lineas').value)
        self.n_recup = int(self.get_parameter('n_recuperar_lineas').value)
        self.v_recup = float(self.get_parameter('v_recuperacion').value)
        self.w_recup = float(self.get_parameter('w_recuperacion').value)
        self.t_max_recup = float(self.get_parameter('t_max_recuperacion').value)

        self.frecuencia_hz = float(self.get_parameter('frecuencia_hz').value)
        self.timeout_perc = float(self.get_parameter('timeout_percepcion_s').value)

    def _cb_error(self, msg: Float32):
        self.error_lat = float(msg.data)
        self.recibido_percepcion = True
        self.t_ultima_percepcion = time.perf_counter()

    def _cb_lineas(self, msg: Int8):
        self.lineas_visibles = int(msg.data)
        if self.lineas_visibles > 0:
            self.ultimo_error_valido = self.error_lat
            self.cnt_sin_lineas = 0
            self.cnt_con_lineas += 1
        else:
            self.cnt_sin_lineas += 1
            self.cnt_con_lineas = 0

    def _cb_obs(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.obs_det = msg.data[0] > 0.5
            self.obs_area = float(msg.data[1])
            self.obs_u_norm = float(msg.data[2])
            self.obs_v_bot = float(msg.data[3])
            self.obs_dist = float(msg.data[4])

            # Confirmación visual de obstáculo cercano en el carril
            en_frente = (
                self.obs_det
                and self.obs_area >= self.obs_area_disp
                and 0.05 < self.obs_dist <= self.d_disparo
                and abs(self.obs_u_norm) < 0.65
            )
            if en_frente:
                self.cnt_obs_cerca += 1
            else:
                self.cnt_obs_cerca = 0

            # Confirmación visual de desaparición del obstáculo durante el rebase
            if not self.obs_det:
                self.cnt_obs_libre += 1
            else:
                self.cnt_obs_libre = 0

    def _cambiar_estado(self, nuevo: str, motivo: str):
        if nuevo != self.estado:
            self.get_logger().info(f'FSM: {self.estado} -> {nuevo} ({motivo})')
            self.estado = nuevo
            if nuevo in (self.S5_RECUPERACION, self.S6_PARADA_SEGURA):
                self.integral = 0.0
                self.deriv_filtrada = 0.0

    def _mover_rampa(self, actual: float, objetivo: float, tasa: float, dt: float) -> float:
        paso = tasa * dt
        if actual < objetivo:
            return min(actual + paso, objetivo)
        return max(actual - paso, objetivo)

    def _calcular_pid(self, e_c: float, dt: float) -> float:
        self.integral = max(
            -self.i_max, min(self.i_max, self.integral + e_c * dt)
        )
        deriv_bruta = (e_c - self.e_prev) / dt
        self.deriv_filtrada = (
            self.alpha_d * deriv_bruta + (1.0 - self.alpha_d) * self.deriv_filtrada
        )
        self.e_prev = e_c
        w = self.kp * e_c + self.ki * self.integral + self.kd * self.deriv_filtrada
        return max(-self.w_max, min(self.w_max, w))

    def _publicar(self, v: float, w: float):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)
        self.pub_estado.publish(String(data=self.estado))

    def _ciclo_control(self):
        ahora = time.perf_counter()
        dt = max(min(ahora - self.t_prev, 0.15), 1e-3)
        self.t_prev = ahora

        # Espera segura hasta recibir datos de nodo_percepcion
        if not self.recibido_percepcion:
            self._publicar(0.0, 0.0)
            return

        # Protección si nodo_percepcion deja de publicar
        if (ahora - self.t_ultima_percepcion) > self.timeout_perc:
            self._cambiar_estado(self.S6_PARADA_SEGURA, 'timeout de /rv/error_lateral')
            self._publicar(0.0, 0.0)
            return

        # Regla global RF-11: pérdida de ambas líneas desde S1..S4 -> S5 (RECUPERACIÓN)
        if self.estado in (
            self.S1_SEGUIMIENTO,
            self.S2_EVASION,
            self.S3_AVANCE_REBASE,
            self.S4_REINCORPORACION,
        ) and self.cnt_sin_lineas >= self.n_perdida:
            self.t_inicio_recup = ahora
            self._cambiar_estado(
                self.S5_RECUPERACION, f'pérdida de líneas ({self.cnt_sin_lineas} cuadros)'
            )

        v_cmd = 0.0
        w_cmd = 0.0

        # --- S1: SEGUIMIENTO ---
        if self.estado == self.S1_SEGUIMIENTO:
            self.r_offset = self._mover_rampa(self.r_offset, 0.0, self.rampa_ret, dt)
            e_c = self.error_lat + self.r_offset
            w_cmd = self._calcular_pid(e_c, dt)
            v_cmd = max(self.v_min, self.v_nom * (1.0 - self.kv_curva * abs(e_c)))

            # T1: Disparo visual de evasión (RF-07)
            if self.cnt_obs_cerca >= self.n_det:
                # Si el obstáculo estuviera claramente descentrado, elige el flanco más ancho
                if abs(self.obs_u_norm) > 0.15:
                    self.signo_rebase = 1.0 if self.obs_u_norm > 0.0 else -1.0
                else:
                    self.signo_rebase = 1.0 if self.lado_rebase == 'izq' else -1.0
                self.t_inicio_rebase = ahora
                self.dist_post_fov = 0.0
                self.cnt_obs_libre = 0
                self._cambiar_estado(
                    self.S2_EVASION,
                    f'obstáculo d={self.obs_dist:.2f}m, A={self.obs_area:.0f}px²',
                )

        # --- S2: EVASIÓN ---
        elif self.estado == self.S2_EVASION:
            obj_off = self.signo_rebase * self.offset_rebase
            self.r_offset = self._mover_rampa(self.r_offset, obj_off, self.rampa_off, dt)
            e_c = self.error_lat + self.r_offset
            w_cmd = self._calcular_pid(e_c, dt)
            v_cmd = max(self.v_min, self.v_rebase * (1.0 - 0.35 * abs(e_c)))

            # T2: Obstáculo desplazado fuera de la franja central o fuera del FOV + línea visible
            obs_fuera_centro = (not self.obs_det) or (
                self.signo_rebase * self.obs_u_norm >= self.u_obs_desp
            )
            if obs_fuera_centro and abs(self.r_offset) >= 0.85 * self.offset_rebase and self.lineas_visibles > 0:
                self.dist_post_fov = 0.0
                self._cambiar_estado(
                    self.S3_AVANCE_REBASE,
                    f'obstáculo despejado (u={self.obs_u_norm:+.2f}, lin={self.lineas_visibles})',
                )
            elif (ahora - self.t_inicio_rebase) > self.watchdog_s:
                self._cambiar_estado(self.S4_REINCORPORACION, 'watchdog seguridad S2')

        # --- S3: AVANCE_REBASE ---
        elif self.estado == self.S3_AVANCE_REBASE:
            obj_off = self.signo_rebase * self.offset_rebase
            self.r_offset = self._mover_rampa(self.r_offset, obj_off, self.rampa_off, dt)
            e_c = self.error_lat + self.r_offset
            w_cmd = self._calcular_pid(e_c, dt)
            v_cmd = self.v_rebase

            # Solo acumula distancia de holgura geométrica una vez confirmada visualmente la salida del obstáculo
            if self.cnt_obs_libre >= self.n_libre:
                self.dist_post_fov += v_cmd * dt
            else:
                self.dist_post_fov = 0.0

            # T3 (RF-09): Condición visual (obstáculo ausente >= N cuadros + carril visible) + holgura chasis
            if (
                self.cnt_obs_libre >= self.n_libre
                and self.dist_post_fov >= self.d_holgura
                and self.lineas_visibles > 0
            ):
                self.cnt_reincorp = 0
                self._cambiar_estado(
                    self.S4_REINCORPORACION,
                    f'obstáculo superado visualmente ({self.cnt_obs_libre} cuadros) + holgura {self.dist_post_fov:.2f}m',
                )
            elif (ahora - self.t_inicio_rebase) > self.watchdog_s:
                self._cambiar_estado(self.S4_REINCORPORACION, 'watchdog seguridad S3')

        # --- S4: REINCORPORACIÓN ---
        elif self.estado == self.S4_REINCORPORACION:
            self.r_offset = self._mover_rampa(self.r_offset, 0.0, self.rampa_ret, dt)
            e_c = self.error_lat + self.r_offset
            w_cmd = self._calcular_pid(e_c, dt)
            v_cmd = max(self.v_min, (self.v_rebase + 0.02) * (1.0 - 0.4 * abs(e_c)))

            # T4 (RF-10): Ambas líneas visibles y error centrado durante N cuadros consecutivos
            if (
                abs(self.r_offset) < 0.02
                and self.lineas_visibles == 3
                and abs(self.error_lat) <= self.err_reinc_max
            ):
                self.cnt_reincorp += 1
            else:
                self.cnt_reincorp = 0

            if self.cnt_reincorp >= self.n_reinc:
                self.r_offset = 0.0
                self._cambiar_estado(
                    self.S1_SEGUIMIENTO, f'eje central recuperado (e={self.error_lat:+.2f})'
                )

        # --- S5: RECUPERACIÓN ---
        elif self.estado == self.S5_RECUPERACION:
            signo_busq = 1.0 if self.ultimo_error_valido >= 0.0 else -1.0
            v_cmd = self.v_recup
            w_cmd = signo_busq * self.w_recup

            if self.cnt_con_lineas >= self.n_recup:
                self.r_offset = 0.0
                self._cambiar_estado(
                    self.S1_SEGUIMIENTO, f'líneas reencontradas (lin={self.lineas_visibles})'
                )
            elif (ahora - self.t_inicio_recup) > self.t_max_recup:
                self._cambiar_estado(self.S6_PARADA_SEGURA, 'tiempo máximo de recuperación agotado')

        # --- S6: PARADA_SEGURA ---
        else:
            v_cmd = 0.0
            w_cmd = 0.0

        self._publicar(v_cmd, w_cmd)

    def detener_robot(self):
        try:
            self._publicar(0.0, 0.0)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoControlFSM()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener_robot()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()