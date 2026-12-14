#!/usr/bin/env bash
set -u

source /opt/ros/humble/setup.bash
source /rv/ros2_ws/install/setup.bash

PERC_YAML="/rv/ros2_ws/src/rv_perception/config/percepcion.yaml"
CTRL_YAML="/rv/ros2_ws/src/rv_control/config/control.yaml"
METR_YAML="/rv/ros2_ws/src/rv_control/config/metricas.yaml"
OUT_DIR="/rv/resultados"
mkdir -p "$OUT_DIR"

limpiar() {
  pkill -9 -f "ign gazebo" 2>/dev/null || true
  pkill -9 -f "parameter_bridge" 2>/dev/null || true
  pkill -9 -f "nodo_percepcion" 2>/dev/null || true
  pkill -9 -f "nodo_control_fsm" 2>/dev/null || true
  pkill -9 -f "nodo_perturbacion" 2>/dev/null || true
  pkill -9 -f "nodo_metricas" 2>/dev/null || true
  sleep 2
}

correr_escenario() {
  local NOMBRE="$1"
  local MUNDO="$2"
  local VUELTAS="$3"
  local SIGMA="$4"

  echo "================================================================"
  echo " INICIANDO ESCENARIO: $NOMBRE ($MUNDO, $VUELTAS vueltas, sigma=$SIGMA)"
  echo "================================================================"
  limpiar

  ros2 launch rv_gazebo simulacion.launch.py gui:=false mundo:="$MUNDO" \
    > "$OUT_DIR/log_gazebo_${NOMBRE}.txt" 2>&1 &
  sleep 10

  if [[ "$SIGMA" != "0" ]]; then
    ros2 run rv_control nodo_perturbacion --ros-args -p sigma_ruido:="$SIGMA" \
      > "$OUT_DIR/log_pert_${NOMBRE}.txt" 2>&1 &
    sleep 2
    ros2 run rv_perception nodo_percepcion --ros-args \
      --params-file "$PERC_YAML" -r /camera/image_raw:=/camera/image_perturbada \
      > "$OUT_DIR/log_perc_${NOMBRE}.txt" 2>&1 &
  else
    ros2 run rv_perception nodo_percepcion --ros-args --params-file "$PERC_YAML" \
      > "$OUT_DIR/log_perc_${NOMBRE}.txt" 2>&1 &
  fi
  sleep 3

  ros2 run rv_control nodo_control_fsm --ros-args --params-file "$CTRL_YAML" \
    > "$OUT_DIR/log_ctrl_${NOMBRE}.txt" 2>&1 &
  sleep 1

  # nodo_metricas corre en primer plano hasta completar las N vueltas
  ros2 run rv_control nodo_metricas --ros-args --params-file "$METR_YAML" \
    -p escenario:="$NOMBRE" -p meta_vueltas:="$VUELTAS" \
    2>&1 | tee "$OUT_DIR/resumen_${NOMBRE}.log"

  limpiar
}

correr_oclusion_rf11() {
  echo "================================================================"
  echo " PRUEBA RF-11: OCLUSIÓN BREVE (0.6 s -> RECUPERACION -> SEGUIMIENTO)"
  echo "               Y OCLUSIÓN TOTAL (3.0 s -> PARADA_SEGURA)"
  echo "================================================================"

  for CASO in "breve:0.6:16" "total:3.0:18"; do
    IFS=":" read -r ETIQ DUR TOT <<< "$CASO"
    echo "--- Caso RF-11: oclusión $ETIQ (${DUR}s) ---"
    limpiar
    ros2 launch rv_gazebo simulacion.launch.py gui:=false mundo:=pista_ovalada.sdf \
      > "$OUT_DIR/log_gazebo_rf11_${ETIQ}.txt" 2>&1 &
    sleep 10
    ros2 run rv_control nodo_perturbacion --ros-args \
      -p oclusion_inicio_s:=5.0 -p oclusion_duracion_s:="$DUR" \
      > "$OUT_DIR/log_pert_rf11_${ETIQ}.txt" 2>&1 &
    sleep 1
    ros2 run rv_perception nodo_percepcion --ros-args \
      --params-file "$PERC_YAML" -r /camera/image_raw:=/camera/image_perturbada \
      > "$OUT_DIR/log_perc_rf11_${ETIQ}.txt" 2>&1 &
    sleep 2
    timeout "${TOT}s" ros2 run rv_control nodo_control_fsm --ros-args --params-file "$CTRL_YAML" \
      2>&1 | tee "$OUT_DIR/resumen_rf11_${ETIQ}.log" || true
    limpiar
  done
}

MODO="${1:-normal}"
VUELTAS="${2:-10}"

case "$MODO" in
  normal)   correr_escenario "normal"   "pista_ovalada.sdf"          "$VUELTAS" "0" ;;
  luz_baja) correr_escenario "luz_baja" "pista_ovalada_luz_baja.sdf" "$VUELTAS" "0" ;;
  luz_alta) correr_escenario "luz_alta" "pista_ovalada_luz_alta.sdf" "$VUELTAS" "0" ;;
  ruido)    correr_escenario "ruido"    "pista_ovalada.sdf"          "$VUELTAS" "15.0" ;;
  rf11)     correr_oclusion_rf11 ;;
  todo)
    correr_escenario "normal"   "pista_ovalada.sdf"          "$VUELTAS" "0"
    correr_escenario "luz_baja" "pista_ovalada_luz_baja.sdf" "$VUELTAS" "0"
    correr_escenario "luz_alta" "pista_ovalada_luz_alta.sdf" "$VUELTAS" "0"
    correr_escenario "ruido"    "pista_ovalada.sdf"          "$VUELTAS" "15.0"
    correr_oclusion_rf11
    ;;
  *)
    echo "Uso: bash scripts/ejecutar_bateria_hito3.sh [normal|luz_baja|luz_alta|ruido|rf11|todo] [vueltas=10]"
    exit 1
    ;;
esac