import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Float32MultiArray, Int8
from cv_bridge import CvBridge


class NodoPercepcion(Node):
    """Nodo de percepción visual monocular (exclusivamente /camera/image_raw)."""

    def __init__(self):
        super().__init__('nodo_percepcion')
        self.bridge = CvBridge()

        # Declaración de todos los parámetros externos (config/percepcion.yaml)
        self.declare_parameter('roi_carril_y', [55, 145])
        self.declare_parameter('roi_obs_y', [5, 215])
        self.declare_parameter('gauss_kernel', 5)
        self.declare_parameter('gauss_sigma', 1.0)
        self.declare_parameter('clahe_habilitado', True)
        self.declare_parameter('clahe_umbral_brillo', 75.0)
        self.declare_parameter('clahe_clip', 2.0)
        self.declare_parameter('clahe_grid', 4)
        self.declare_parameter('otsu_thresh_min', 130)
        self.declare_parameter('morf_open', 3)
        self.declare_parameter('morf_close', 5)
        self.declare_parameter('pesos_franjas', [0.25, 0.45, 0.30])
        self.declare_parameter('ancho_carril_px', [291.0, 232.0, 173.0])
        self.declare_parameter('min_pixeles_linea', 12)
        self.declare_parameter('hsv_rojo_bajo1', [0, 90, 45])
        self.declare_parameter('hsv_rojo_alto1', [10, 255, 255])
        self.declare_parameter('hsv_rojo_bajo2', [170, 90, 45])
        self.declare_parameter('hsv_rojo_alto2', [180, 255, 255])
        self.declare_parameter('morf_obs', 5)
        self.declare_parameter('obs_area_min', 120.0)
        self.declare_parameter('obs_ratio_min', 0.45)
        self.declare_parameter('obs_ratio_max', 2.2)
        self.declare_parameter('camara_altura_m', 0.25)
        self.declare_parameter('camara_pitch_deg', 35.0)
        self.declare_parameter('camara_hfov_deg', 78.0)
        self.declare_parameter('publicar_debug', True)

        self._cargar_parametros()

        # Suscripción ÚNICA permitida del entorno
        self.sub_img = self.create_subscription(
            Image, '/camera/image_raw', self._callback_imagen, 10
        )

        # Publicadores definidos en la arquitectura (Sección VII, Tabla V)
        self.pub_error = self.create_publisher(Float32, '/rv/error_lateral', 10)
        # Máscara de bits: 0=ninguna, 1=solo izq, 2=solo der, 3=ambas
        self.pub_lineas = self.create_publisher(Int8, '/rv/lineas_visibles', 10)
        # [detectado (0/1), area_px, u_norm (-1..1), v_bot, d_est_m]
        self.pub_obs = self.create_publisher(Float32MultiArray, '/rv/obstaculo', 10)
        self.pub_debug = self.create_publisher(Image, '/rv/debug_image', 10)

        self.ultimo_x_centro = None
        self.t_prev = time.perf_counter()
        self.fps_suavizado = 0.0
        self.get_logger().info('nodo_percepcion iniciado: escuchando /camera/image_raw')

    def _cargar_parametros(self):
        self.roi_carril_y = list(self.get_parameter('roi_carril_y').value)
        self.roi_obs_y = list(self.get_parameter('roi_obs_y').value)

        gk = int(self.get_parameter('gauss_kernel').value)
        self.gauss_k = gk if gk % 2 == 1 else gk + 1
        self.gauss_sigma = float(self.get_parameter('gauss_sigma').value)

        self.clahe_hab = bool(self.get_parameter('clahe_habilitado').value)
        self.clahe_brillo = float(self.get_parameter('clahe_umbral_brillo').value)
        clip = float(self.get_parameter('clahe_clip').value)
        grid = int(self.get_parameter('clahe_grid').value)
        self.clahe = cv2.createCLAHE(clipLimit=clip, tileGridSize=(grid, grid))

        self.otsu_min = int(self.get_parameter('otsu_thresh_min').value)
        ko = int(self.get_parameter('morf_open').value)
        kc = int(self.get_parameter('morf_close').value)
        km = int(self.get_parameter('morf_obs').value)
        self.k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ko, ko))
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kc, kc))
        self.k_obs = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (km, km))

        self.pesos = [float(x) for x in self.get_parameter('pesos_franjas').value]
        self.anchos_px = [float(x) for x in self.get_parameter('ancho_carril_px').value]
        self.min_px = int(self.get_parameter('min_pixeles_linea').value)

        self.hsv_b1 = np.array(self.get_parameter('hsv_rojo_bajo1').value, dtype=np.uint8)
        self.hsv_a1 = np.array(self.get_parameter('hsv_rojo_alto1').value, dtype=np.uint8)
        self.hsv_b2 = np.array(self.get_parameter('hsv_rojo_bajo2').value, dtype=np.uint8)
        self.hsv_a2 = np.array(self.get_parameter('hsv_rojo_alto2').value, dtype=np.uint8)
        self.obs_area_min = float(self.get_parameter('obs_area_min').value)
        self.obs_rmin = float(self.get_parameter('obs_ratio_min').value)
        self.obs_rmax = float(self.get_parameter('obs_ratio_max').value)

        self.cam_h = float(self.get_parameter('camara_altura_m').value)
        self.cam_pitch = math.radians(float(self.get_parameter('camara_pitch_deg').value))
        self.cam_hfov = math.radians(float(self.get_parameter('camara_hfov_deg').value))
        self.pub_dbg_flag = bool(self.get_parameter('publicar_debug').value)

    def _callback_imagen(self, msg: Image):
        t_in = time.perf_counter()
        dt = max(t_in - self.t_prev, 1e-4)
        self.t_prev = t_in
        fps_inst = 1.0 / dt
        self.fps_suavizado = (
            fps_inst if self.fps_suavizado == 0.0
            else 0.85 * self.fps_suavizado + 0.15 * fps_inst
        )

        # 1. Adquisición (rgb8 -> BGR NumPy)
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        H, W = bgr.shape[:2]
        fx = (W / 2.0) / math.tan(self.cam_hfov / 2.0)

        # 2. Preprocesamiento (Gaussiano 5x5)
        suave = cv2.GaussianBlur(bgr, (self.gauss_k, self.gauss_k), self.gauss_sigma)

        # --- RAMA A: SEGMENTACIÓN DE LÍNEAS BLANCAS (UNIDAD 2) ---
        y1_c = max(0, min(H - 1, int(self.roi_carril_y[0])))
        y2_c = max(y1_c + 3, min(H, int(self.roi_carril_y[1])))
        roi_carril = suave[y1_c:y2_c, :]
        gris = cv2.cvtColor(roi_carril, cv2.COLOR_BGR2GRAY)

        if self.clahe_hab and float(np.mean(gris)) < self.clahe_brillo:
            gris = self.clahe.apply(gris)

        # Umbral Otsu acotado inferiormente para no segmentar ruido si falta blanco
        t_otsu, _ = cv2.threshold(gris, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        umbral_eff = max(int(t_otsu), self.otsu_min)
        _, mask_lineas = cv2.threshold(gris, umbral_eff, 255, cv2.THRESH_BINARY)

        # Morfología matemática: apertura (elimina ruido) + cierre (une trazos)
        mask_lineas = cv2.morphologyEx(mask_lineas, cv2.MORPH_OPEN, self.k_open)
        mask_lineas = cv2.morphologyEx(mask_lineas, cv2.MORPH_CLOSE, self.k_close)

        # 4A. Estimación de trayectoria por 3 franjas horizontales + respaldo monoborde
        h_roi = mask_lineas.shape[0]
        h_franja = h_roi // 3
        ref_x = W / 2.0 if self.ultimo_x_centro is None else self.ultimo_x_centro
        ref_split = int(np.clip(ref_x, W * 0.2, W * 0.8))

        # Orden en YAML: [cercana, media, lejana] -> índices de franja de abajo hacia arriba
        rangos = [
            (2 * h_franja, h_roi),     # 0: cercana (parte baja de ROI)
            (h_franja, 2 * h_franja),  # 1: media
            (0, h_franja),             # 2: lejana (parte alta de ROI)
        ]

        suma_pesos = 0.0
        suma_xc = 0.0
        vio_izq = False
        vio_der = False
        puntos_debug = []

        for idx, (fa, fb) in enumerate(rangos):
            franja = mask_lineas[fa:fb, :]
            y_vis = y1_c + (fa + fb) // 2

            cols_izq = np.where(franja[:, :ref_split] > 0)[1]
            cols_der = np.where(franja[:, ref_split:] > 0)[1] + ref_split

            x_l = float(np.mean(cols_izq)) if len(cols_izq) >= self.min_px else None
            x_r = float(np.mean(cols_der)) if len(cols_der) >= self.min_px else None

            if x_l is not None:
                vio_izq = True
            if x_r is not None:
                vio_der = True

            ancho_esp = self.anchos_px[idx] if idx < len(self.anchos_px) else 220.0
            if x_l is not None and x_r is not None:
                x_c = 0.5 * (x_l + x_r)
            elif x_l is not None:
                x_c = x_l + 0.5 * ancho_esp
            elif x_r is not None:
                x_c = x_r - 0.5 * ancho_esp
            else:
                x_c = None

            if x_c is not None:
                peso = self.pesos[idx] if idx < len(self.pesos) else 0.33
                suma_xc += peso * x_c
                suma_pesos += peso
                puntos_debug.append((x_l, x_r, x_c, y_vis))

        lineas_mask = (1 if vio_izq else 0) + (2 if vio_der else 0)
        if suma_pesos > 0.0:
            x_centro = suma_xc / suma_pesos
            self.ultimo_x_centro = x_centro
            # Positivo si el eje está a la izquierda (giro antihorario w > 0)
            error_norm = float(np.clip((W / 2.0 - x_centro) / (W / 2.0), -1.0, 1.0))
        else:
            x_centro = W / 2.0
            error_norm = 0.0

        # --- RAMA B: DETECCIÓN DE OBSTÁCULO ROJO EN HSV ---
        y1_o = max(0, min(H - 1, int(self.roi_obs_y[0])))
        y2_o = max(y1_o + 3, min(H, int(self.roi_obs_y[1])))
        hsv_obs = cv2.cvtColor(suave[y1_o:y2_o, :], cv2.COLOR_BGR2HSV)

        m1 = cv2.inRange(hsv_obs, self.hsv_b1, self.hsv_a1)
        m2 = cv2.inRange(hsv_obs, self.hsv_b2, self.hsv_a2)
        mask_obs = cv2.bitwise_or(m1, m2)
        mask_obs = cv2.morphologyEx(mask_obs, cv2.MORPH_OPEN, self.k_obs)
        mask_obs = cv2.morphologyEx(mask_obs, cv2.MORPH_CLOSE, self.k_obs)

        contornos, _ = cv2.findContours(mask_obs, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        obs_det = 0.0
        obs_area = 0.0
        obs_u_norm = 0.0
        obs_v_bot = 0.0
        obs_dist = -1.0
        mejor_box = None

        for cnt in contornos:
            area = float(cv2.contourArea(cnt))
            if area < self.obs_area_min:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            ratio = bw / max(float(bh), 1.0)
            if self.obs_rmin <= ratio <= self.obs_rmax and area > obs_area:
                obs_det = 1.0
                obs_area = area
                u_cx = bx + bw / 2.0
                obs_u_norm = float(np.clip((u_cx - W / 2.0) / (W / 2.0), -1.0, 1.0))
                obs_v_bot = float(y1_o + by + bh)
                ang = self.cam_pitch + math.atan((obs_v_bot - H / 2.0) / fx)
                obs_dist = float(self.cam_h / math.tan(ang)) if ang > 0.02 else 9.99
                mejor_box = (bx, y1_o + by, bw, bh)

        # 5. Publicación en tópicos ROS 2
        self.pub_error.publish(Float32(data=error_norm))
        self.pub_lineas.publish(Int8(data=int(lineas_mask)))
        self.pub_obs.publish(Float32MultiArray(
            data=[obs_det, obs_area, obs_u_norm, obs_v_bot, obs_dist]
        ))

        lat_ms = (time.perf_counter() - t_in) * 1000.0

        # Imagen de depuración compuesta (izquierda: anotada | derecha: máscaras U2)
        if self.pub_dbg_flag:
            vis = bgr.copy()
            cv2.rectangle(vis, (0, y1_c), (W - 1, y2_c), (255, 220, 0), 1)
            cv2.rectangle(vis, (0, y1_o), (W - 1, y2_o), (0, 140, 255), 1)
            cv2.line(vis, (W // 2, y1_c), (W // 2, y2_c), (120, 120, 120), 1)

            for x_l, x_r, x_c, y_v in puntos_debug:
                if x_l is not None:
                    cv2.circle(vis, (int(x_l), y_v), 4, (0, 255, 0), -1)
                if x_r is not None:
                    cv2.circle(vis, (int(x_r), y_v), 4, (0, 255, 255), -1)
                cv2.circle(vis, (int(x_c), y_v), 4, (255, 0, 255), -1)

            if suma_pesos > 0.0:
                cv2.line(vis, (int(x_centro), y1_c), (int(x_centro), y2_c), (255, 0, 255), 2)

            if mejor_box is not None:
                bx, by, bw, bh = mejor_box
                cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), (0, 0, 255), 2)
                cv2.putText(
                    vis, f'OBS {obs_dist:.2f}m', (max(2, bx - 10), min(H - 6, by + bh + 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 255), 1
                )

            hud1 = f'FPS:{self.fps_suavizado:4.1f}  Lat:{lat_ms:4.1f}ms  e:{error_norm:+.2f}'
            hud2 = f'Lin:{lineas_mask}  Otsu:{umbral_eff}  Obs:{obs_dist:.2f}m' if obs_det > 0.5 else f'Lin:{lineas_mask}  Otsu:{umbral_eff}  Obs:NO'
            cv2.rectangle(vis, (0, H - 30), (W, H), (20, 20, 20), -1)
            cv2.putText(vis, hud1, (4, H - 17), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
            cv2.putText(vis, hud2, (4, H - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 200), 1)

            # Panel derecho: máscara combinada (líneas blancas + obstáculo en rojo)
            panel_mask = np.zeros((H, W, 3), dtype=np.uint8)
            panel_mask[y1_c:y2_c, :, 0] = mask_lineas
            panel_mask[y1_c:y2_c, :, 1] = mask_lineas
            panel_mask[y1_c:y2_c, :, 2] = mask_lineas
            panel_mask[y1_o:y2_o, :, 2] = np.maximum(panel_mask[y1_o:y2_o, :, 2], mask_obs)
            cv2.putText(panel_mask, 'Mascara U2 (Otsu+Morf / HSV)', (6, 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 220, 255), 1)

            comp = np.hstack([vis, panel_mask])
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(comp, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoPercepcion()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()