import csv
import glob
import math
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT_DIR = '/home/rv/robot-vision/docs/figuras_hito3'
os.makedirs(OUT_DIR, exist_ok=True)

plt.rcParams.update({
    'font.family': 'serif',
    'font.size': 9,
    'axes.labelsize': 9,
    'axes.titlesize': 10,
    'legend.fontsize': 8,
    'figure.dpi': 300,
})

# --- Cargar vuelta 2 del escenario normal (estado estacionario completo) ---
csv_normal = sorted(glob.glob('/rv/resultados/normal_*_muestras.csv'))[-1]
rows = [r for r in csv.DictReader(open(csv_normal)) if int(r['vuelta']) == 2]

t0 = float(rows[0]['t_s'])
t = np.array([float(r['t_s']) - t0 for r in rows])
x = np.array([float(r['x']) for r in rows])
y = np.array([float(r['y']) for r in rows])
est = [r['estado_fsm'] for r in rows]
v_cmd = np.array([float(r['v_cmd']) for r in rows])
w_cmd = np.array([float(r['w_cmd']) for r in rows])

# Error lateral con signo respecto al eje central del óvalo (recta L=3m, R=1m)
xc_ref = np.clip(x, -1.5, 1.5)
err_cm = (np.hypot(x - xc_ref, y) - 1.0) * 100.0
err_abs_cm = np.abs(err_cm)

def generar_ovalo(radio, n=600):
    pts = []
    for xv in np.linspace(-1.5, 1.5, n // 4):
        pts.append((xv, -radio))
    for a in np.linspace(-math.pi / 2, math.pi / 2, n // 4):
        pts.append((1.5 + radio * math.cos(a), radio * math.sin(a)))
    for xv in np.linspace(1.5, -1.5, n // 4):
        pts.append((xv, radio))
    for a in np.linspace(math.pi / 2, 3 * math.pi / 2, n // 4):
        pts.append((-1.5 + radio * math.cos(a), radio * math.sin(a)))
    pts.append(pts[0])
    arr = np.array(pts)
    return arr[:, 0], arr[:, 1]

colores_fsm = {
    'SEGUIMIENTO': '#1f77b4',
    'EVASION': '#ff7f0e',
    'AVANCE_REBASE': '#d62728',
    'REINCORPORACION': '#2ca02c',
    'RECUPERACION': '#9467bd',
    'PARADA_SEGURA': '#000000',
}

# =========================================================================
# FIGURA 1: Trayectoria (x, y) completa + zoom de rebase por estado FSM
# =========================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.2, 3.2), gridspec_kw={'width_ratios': [1.35, 1.0]})

for ax in (ax1, ax2):
    xi, yi = generar_ovalo(0.70)
    xo, yo = generar_ovalo(1.30)
    xc, yc = generar_ovalo(1.00)
    ax.plot(xi, yi, 'k-', lw=1.0, label='Bordes de carril')
    ax.plot(xo, yo, 'k-', lw=1.0)
    ax.plot(xc, yc, 'k--', lw=0.7, alpha=0.5, label='Eje central')
    ax.add_patch(Rectangle((0.75, -1.05), 0.10, 0.10, fc='#cc0000', ec='k', lw=0.8, zorder=5, label='Obstáculo'))

vistos = set()
for i in range(len(x) - 1):
    s = est[i]
    lbl = s if s not in vistos else None
    vistos.add(s)
    c = colores_fsm.get(s, '#333333')
    ax1.plot(x[i:i+2], y[i:i+2], color=c, lw=1.6, label=lbl)
    ax2.plot(x[i:i+2], y[i:i+2], color=c, lw=2.0)

ax1.set_aspect('equal')
ax1.set_xlim(-2.95, 2.95)
ax1.set_ylim(-1.45, 1.45)
ax1.set_xlabel('x (m)')
ax1.set_ylabel('y (m)')
ax1.set_title('(a) Trayectoria completa (vuelta 2)')
ax1.grid(True, ls=':', alpha=0.5)

ax2.set_xlim(0.0, 1.55)
ax2.set_ylim(-1.35, -0.65)
ax2.set_xlabel('x (m)')
ax2.set_ylabel('y (m)')
ax2.set_title('(b) Detalle de maniobra de rebase')
ax2.grid(True, ls=':', alpha=0.5)

handles, labels = ax1.get_legend_handles_labels()
fig.legend(handles, labels, loc='lower center', ncol=4, frameon=True, bbox_to_anchor=(0.5, -0.02))
plt.tight_layout(rect=[0, 0.11, 1, 1])
plt.savefig(f'{OUT_DIR}/fig1_trayectoria_fsm.png', bbox_inches='tight')
plt.close()

# =========================================================================
# FIGURA 2: Error lateral y comandos (v, w) a lo largo de una vuelta
# =========================================================================
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.0, 4.2), sharex=True)

# Sombreado de estados no nominales
i = 0
while i < len(est):
    if est[i] != 'SEGUIMIENTO':
        s = est[i]
        j = i
        while j < len(est) and est[j] == s:
            j += 1
        for ax in (ax1, ax2):
            ax.axvspan(t[i], t[j - 1], color=colores_fsm.get(s, '#ccc'), alpha=0.15)
        i = j
    else:
        i += 1

ax1.plot(t, err_abs_cm, color='#1f77b4', lw=1.2, label='|Error lateral| (cm)')
ax1.axhline(3.0, color='#2ca02c', ls='--', lw=1.0, label='Límite seguimiento (3,0 cm / 5 %)')
ax1.axhline(21.75, color='#d62728', ls=':', lw=1.1, label='Límite rebase (< 21,75 cm)')
ax1.set_ylabel('|e_lat| (cm)')
ax1.set_title('Perfil temporal de error lateral y acciones de control (escenario normal)')
ax1.grid(True, ls=':', alpha=0.5)
ax1.legend(loc='upper right', ncol=2)

ax2.plot(t, v_cmd, color='#1f77b4', lw=1.2, label='v (m/s)')
ax2.set_ylabel('v (m/s)', color='#1f77b4')
ax2.set_xlabel('Tiempo de vuelta (s)')
ax2.set_ylim(0.0, 0.28)
ax2.grid(True, ls=':', alpha=0.5)

ax2b = ax2.twinx()
ax2b.plot(t, w_cmd, color='#ff7f0e', lw=1.1, alpha=0.85, label='ω (rad/s)')
ax2b.set_ylabel('ω (rad/s)', color='#ff7f0e')

l1, lb1 = ax2.get_legend_handles_labels()
l2, lb2 = ax2b.get_legend_handles_labels()
ax2.legend(l1 + l2, lb1 + lb2, loc='upper right')

plt.tight_layout()
plt.savefig(f'{OUT_DIR}/fig2_error_control_tiempo.png', bbox_inches='tight')
plt.close()

# =========================================================================
# FIGURA 3: Comparativa estadística (N=10 vueltas x 4 escenarios)
# =========================================================================
escenarios = ['Normal', 'Luz baja', 'Luz alta', 'Ruido\n(σ=15)']
x_pos = np.arange(len(escenarios))
w_bar = 0.25

err_glob = [1.90, 1.89, 1.91, 1.91]
err_rect = [1.08, 1.06, 1.10, 1.10]
err_curv = [2.54, 2.53, 2.53, 2.54]
max_reb  = [17.61, 16.68, 17.89, 17.97]
max_reb_sd = [0.04, 0.03, 0.04, 0.06]
lat_ms   = [16.19, 15.97, 16.02, 15.92]
lat_sd   = [0.30, 0.31, 0.34, 0.27]

fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(7.4, 2.8))

ax1.bar(x_pos - w_bar, err_rect, w_bar, label='Recta', color='#4e79a7')
ax1.bar(x_pos,         err_glob, w_bar, label='Global', color='#f28e2b')
ax1.bar(x_pos + w_bar, err_curv, w_bar, label='Curva', color='#e15759')
ax1.axhline(3.0, color='k', ls='--', lw=1.0, label='Límite 3,0 cm')
ax1.set_xticks(x_pos)
ax1.set_xticklabels(escenarios)
ax1.set_ylabel('Error lateral (cm)')
ax1.set_ylim(0, 3.6)
ax1.set_title('(a) Seguimiento (RNF-02)')
ax1.grid(True, axis='y', ls=':', alpha=0.5)
ax1.legend(loc='upper right', fontsize=7)

ax2.bar(x_pos, max_reb, 0.5, yerr=max_reb_sd, capsize=3, color='#59a14f')
ax2.axhline(21.75, color='#d62728', ls='--', lw=1.0, label='Límite 21,75 cm')
ax2.axhline(13.25, color='k', ls=':', lw=1.0, label='Mín. libre 13,25 cm')
ax2.set_xticks(x_pos)
ax2.set_xticklabels(escenarios)
ax2.set_ylabel('Desplazamiento máx. (cm)')
ax2.set_ylim(0, 25)
ax2.set_title('(b) Margen en rebase')
ax2.grid(True, axis='y', ls=':', alpha=0.5)
ax2.legend(loc='lower right', fontsize=7)

ax3.bar(x_pos, lat_ms, 0.5, yerr=lat_sd, capsize=3, color='#76b7b2')
ax3.axhline(50.0, color='#d62728', ls='--', lw=1.0, label='Límite 50 ms')
ax3.set_xticks(x_pos)
ax3.set_xticklabels(escenarios)
ax3.set_ylabel('Latencia media (ms)')
ax3.set_ylim(0, 56)
ax3.set_title('(c) Latencia (29,6 FPS)')
ax3.grid(True, axis='y', ls=':', alpha=0.5)
ax3.legend(loc='upper right', fontsize=7)

plt.tight_layout()
plt.savefig(f'{OUT_DIR}/fig3_comparativa_escenarios.png', bbox_inches='tight')
plt.close()

print('Figuras generadas correctamente en:', OUT_DIR)