# Validación Multi-Iluminación de `nodo_percepcion` (Hito 2)

Pruebas ejecutadas en Gazebo Fortress (320 × 240 px, `rgb8` @ 30 Hz) usando el mismo archivo `config/percepcion.yaml` (`roi_carril_y: [55, 145]`, `roi_obs_y: [5, 215]`, Otsu acotado + morfología + HSV) sin modificar código ni parámetros entre escenarios:

| Escenario | Archivo de mundo | FPS | Latencia (ms) | Líneas (`Lin`) | Error `e(t)` | Distancia obstáculo |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| Iluminación normal | `pista_ovalada.sdf` | 26,8 | 3,1 | 3 (ambas) | +0,00 | 1,80 m |
| Iluminación baja | `pista_ovalada_luz_baja.sdf` | 26,0 | 1,2 | 3 (ambas) | +0,00 | 1,85 m |
| Iluminación alta | `pista_ovalada_luz_alta.sdf` | 25,1 | 2,3 | 3 (ambas) | +0,00 | 1,80 m |

## Conclusión de verificación
* Cumple **RNF-01** (`≥ 15 FPS`) y **RNF-09** (`≤ 50 ms`) en los tres niveles de iluminación.
* Cumple **RF-02** y **RF-06**: máscaras binarias de la Unidad 2 y HSV libres de ruido, con detección continua de ambas líneas blancas y del obstáculo estático rojo.
* Evidencia gráfica adjunta: `docs/evidencia_percepcion_3_luces.png`.