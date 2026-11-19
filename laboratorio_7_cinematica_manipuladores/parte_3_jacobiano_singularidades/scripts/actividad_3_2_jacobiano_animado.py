import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR PLANO 2R
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

r_min = abs(L1 - L2)  # 0.20 m
r_max = L1 + L2       # 1.00 m

# Mantenemos q1 fijo en 35° para apreciar claramente cómo q2 pliega y extiende el brazo
q1_fijo_deg = 35.0
q1 = np.deg2rad(q1_fijo_deg)

# Barrido continuo de q2 desde -180° hasta +180° (240 fotogramas)
num_frames = 240
q2_array = np.linspace(-np.pi, np.pi, num_frames)
q2_deg_array = np.rad2deg(q2_array)
det_array = L1 * L2 * np.sin(q2_array)

# ==============================================================================
# 2. CONFIGURACIÓN DE LA FIGURA ANIMADA (2 PANELES)
# ==============================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 6.4))

# --- PANEL IZQUIERDO: Espacio de trabajo y manipulador ---
theta = np.linspace(0, 2 * np.pi, 400)
ax1.fill(r_max * np.cos(theta), r_max * np.sin(theta), color="#1f77b4", alpha=0.06)
ax1.fill(r_min * np.cos(theta), r_min * np.sin(theta), color="#7f7f7f", alpha=0.14)
ax1.plot(r_max * np.cos(theta), r_max * np.sin(theta), "k--", linewidth=1.1, alpha=0.55,
         label=f"Frontera exterior ($r_{{max}}={r_max:.2f}$ m)")
ax1.plot(r_min * np.cos(theta), r_min * np.sin(theta), "k:", linewidth=1.1, alpha=0.55,
         label=f"Frontera interior ($r_{{min}}={r_min:.2f}$ m)")

ax1.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.45)
ax1.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.45)

# Elementos dinámicos del robot
linea_brazo, = ax1.plot([], [], "o-", color="#1f77b4", linewidth=3.8, markersize=7,
                        label="Manipulador 2R", zorder=4)
punto_efector, = ax1.plot([], [], "o", color="#1f77b4", markersize=10,
                          markeredgecolor="black", zorder=6)
traza_efector, = ax1.plot([], [], ":", color="#1f77b4", linewidth=1.4, alpha=0.65,
                          label="Trayectoria del efector", zorder=2)

# Vectores columna del Jacobiano J = [j1 | j2] en el efector final
escala_vec = 0.42
flecha_j1 = ax1.quiver([0], [0], [0], [0], angles="xy", scale_units="xy", scale=1.0,
                       color="#2ca02c", width=0.010, zorder=7,
                       label="Columna $\\vec{j}_1$ (velocidad por $\\dot{q}_1$)")
flecha_j2 = ax1.quiver([0], [0], [0], [0], angles="xy", scale_units="xy", scale=1.0,
                       color="#9467bd", width=0.010, zorder=7,
                       label="Columna $\\vec{j}_2$ (velocidad por $\\dot{q}_2$)")

# Base fija
ax1.scatter([0], [0], color="black", marker="s", s=95, zorder=8, label="Base fija (0,0)")

# Cuadro de estado en tiempo real
texto_estado = ax1.text(
    0.03, 0.96, "", transform=ax1.transAxes, fontsize=9.5,
    verticalalignment="top", fontweight="bold",
    bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#1f77b4", alpha=0.92)
)

ax1.set_title("A) Movimiento del Manipulador y Columnas del Jacobiano", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("X [m]", fontsize=10.5)
ax1.set_ylabel("Y [m]", fontsize=10.5)
ax1.axis("equal")
ax1.set_xlim(-1.18, 1.18)
ax1.set_ylim(-1.18, 1.18)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="lower left", fontsize=8.0, framealpha=0.94)

# --- PANEL DERECHO: Curva del determinante det(J) ---
ax2.plot(q2_deg_array, det_array, color="#1f77b4", linewidth=2.2, alpha=0.35)
curva_progreso, = ax2.plot([], [], color="#1f77b4", linewidth=2.8,
                           label=r"$\det(J) = L_1 L_2 \sin(q_2)$")
ax2.axhline(0, color="black", linestyle="--", linewidth=1.1, label=r"$\det(J) = 0$ (Singularidad)")
ax2.scatter([-180, 0, 180], [0, 0, 0], color="#d62728", s=80, zorder=5,
            label="Puntos singulares ($-180°, 0°, 180°$)")
punto_det, = ax2.plot([], [], "o", color="#2ca02c", markersize=10,
                      markeredgecolor="black", zorder=7)

ax2.set_title("B) Variación en Tiempo Real del Determinante $\\det(J)$", fontsize=11.5, fontweight="bold")
ax2.set_xlabel("Ángulo de la segunda articulación $q_2$ [°]", fontsize=10.5)
ax2.set_ylabel("Determinante del Jacobiano [m²]", fontsize=10.5)
ax2.set_xticks(np.arange(-180, 181, 45))
ax2.set_xlim(-190, 190)
ax2.set_ylim(-0.28, 0.28)
ax2.grid(True, linestyle=":", alpha=0.7)
ax2.legend(loc="upper left", fontsize=8.5, framealpha=0.94)

plt.suptitle("Simulación Dinámica — Jacobiano y Singularidades del Manipulador 2R",
             fontsize=13, fontweight="bold", y=0.97)
plt.tight_layout(rect=[0, 0, 1, 0.93])

# ==============================================================================
# 3. FUNCIÓN DE ACTUALIZACIÓN POR FOTOGRAMA
# ==============================================================================
hist_x, hist_y = [], []

def actualizar(frame):
    global hist_x, hist_y
    if frame == 0:
        hist_x, hist_y = [], []

    q2 = q2_array[frame]
    q2_deg = q2_deg_array[frame]
    det_val = det_array[frame]

    # Cinemática directa
    x1 = L1 * np.cos(q1)
    y1 = L1 * np.sin(q1)
    x2 = x1 + L2 * np.cos(q1 + q2)
    y2 = y1 + L2 * np.sin(q1 + q2)

    hist_x.append(x2)
    hist_y.append(y2)

    # Columnas del Jacobiano J = [j1 | j2]
    j1_x = -L1 * np.sin(q1) - L2 * np.sin(q1 + q2)
    j1_y =  L1 * np.cos(q1) + L2 * np.cos(q1 + q2)
    j2_x = -L2 * np.sin(q1 + q2)
    j2_y =  L2 * np.cos(q1 + q2)

    # Actualizar geometría
    linea_brazo.set_data([0, x1, x2], [0, y1, y2])
    punto_efector.set_data([x2], [y2])
    traza_efector.set_data(hist_x, hist_y)

    # Actualizar flechas de velocidad en el efector final
    flecha_j1.set_offsets([[x2, y2]])
    flecha_j1.set_UVC([j1_x * escala_vec], [j1_y * escala_vec])
    flecha_j2.set_offsets([[x2, y2]])
    flecha_j2.set_UVC([j2_x * escala_vec], [j2_y * escala_vec])

    # Actualizar gráfica del determinante
    curva_progreso.set_data(q2_deg_array[:frame + 1], det_array[:frame + 1])
    punto_det.set_data([q2_deg], [det_val])

    # Detección visual de cercanía a singularidad (|det(J)| < 0.025)
    es_singular = abs(det_val) < 0.025
    if es_singular:
        color_alerta = "#d62728"
        estado_str = "ALERTA: CONFIGURACIÓN SINGULAR\n(Vectores j1 y j2 alineados)"
        linea_brazo.set_color(color_alerta)
        punto_efector.set_color(color_alerta)
        punto_det.set_color(color_alerta)
        texto_estado.get_bbox_patch().set_edgecolor(color_alerta)
        texto_estado.get_bbox_patch().set_facecolor("#fff0f0")
    else:
        color_normal = "#1f77b4"
        estado_str = "Estado: Movilidad normal\n(j1 y j2 linealmente independientes)"
        linea_brazo.set_color(color_normal)
        punto_efector.set_color(color_normal)
        punto_det.set_color("#2ca02c")
        texto_estado.get_bbox_patch().set_edgecolor(color_normal)
        texto_estado.get_bbox_patch().set_facecolor("white")

    texto_estado.set_text(
        f"q1 = {q1_fijo_deg:.0f}°  |  q2 = {q2_deg:6.1f}°\n"
        f"det(J) = {det_val:+.4f} m²\n"
        f"{estado_str}"
    )

    return linea_brazo, punto_efector, traza_efector, flecha_j1, flecha_j2, curva_progreso, punto_det, texto_estado

print("=" * 72)
print("  ANIMACIÓN INICIADA — LISTO PARA GRABAR PANTALLA")
print("  La simulación se repite en bucle continuo. Cierra la ventana para salir.")
print("=" * 72)

anim = FuncAnimation(fig, actualizar, frames=num_frames, interval=45, blit=False, repeat=True)
plt.show()
