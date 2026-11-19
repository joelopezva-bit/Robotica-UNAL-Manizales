import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from roboticstoolbox.tools.trajectory import jtraj

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y TRAYECTORIA (SECCIÓN 7.3 - ACTIVIDAD 4.2)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

q0 = np.deg2rad([0, 0])
qf = np.deg2rad([60, -45])

T = 5.0
num_frames = 160
t = np.linspace(0, T, num_frames)

# Generación de trayectoria articular de quinto orden
traj = jtraj(q0, qf, t)
q = traj.q
qd_deg = np.rad2deg(traj.qd)

q1 = q[:, 0]
q2 = q[:, 1]

# Cinemática directa de cada articulación a lo largo del tiempo
x1 = L1 * np.cos(q1)
y1 = L1 * np.sin(q1)
x2 = x1 + L2 * np.cos(q1 + q2)
y2 = y1 + L2 * np.sin(q1 + q2)

# ==============================================================================
# 2. CONFIGURACIÓN DE LA FIGURA ANIMADA (2 PANELES)
# ==============================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 6.4))

# --- PANEL IZQUIERDO: Movimiento del robot y trayectoria cartesiana ---
theta = np.linspace(0, 2 * np.pi, 400)
ax1.plot((L1 + L2) * np.cos(theta), (L1 + L2) * np.sin(theta),
         color="gray", linestyle=":", linewidth=1.0, alpha=0.45,
         label="Límite exterior ($r_{max} = 1.0$ m)")

# Segmento recto de comparación y puntos extremos fijos
ax1.plot([x2[0], x2[-1]], [y2[0], y2[-1]], color="#ff7f0e", linestyle="--",
         linewidth=2.0, label="Segmento recto de referencia", zorder=2)
ax1.scatter([x2[0]], [y2[0]], color="#2ca02c", s=95, edgecolor="black",
            zorder=5, label=f"Inicio ({x2[0]:.2f}, {y2[0]:.2f}) m")
ax1.scatter([x2[-1]], [y2[-1]], color="#d62728", s=95, edgecolor="black",
            zorder=5, label=f"Final ({x2[-1]:.2f}, {y2[-1]:.2f}) m")
ax1.scatter([0], [0], color="black", marker="s", s=95, zorder=6, label="Base fija (0, 0)")

# Elementos animados del robot y estela cartesiana
linea_brazo, = ax1.plot([], [], "o-", color="#222222", linewidth=3.6, markersize=7,
                        label="Manipulador 2R", zorder=4)
traza_cartesiana, = ax1.plot([], [], "-", color="#1f77b4", linewidth=3.0,
                             label="Trayectoria cartesiana real", zorder=3)
punto_efector, = ax1.plot([], [], "o", color="#1f77b4", markersize=10,
                          markeredgecolor="black", zorder=7)

# Cuadro de telemetría en vivo
texto_info = ax1.text(
    0.03, 0.96, "", transform=ax1.transAxes, fontsize=9.2,
    verticalalignment="top", fontweight="bold",
    bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#1f77b4", alpha=0.92)
)

ax1.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.45)
ax1.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.45)
ax1.set_title("A) Movimiento del Brazo y Arco Cartesiano (XY)", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("X [m]", fontsize=10.5)
ax1.set_ylabel("Y [m]", fontsize=10.5)
ax1.axis("equal")
ax1.set_xlim(-0.15, 1.15)
ax1.set_ylim(-0.15, 1.05)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="lower left", fontsize=8.0, framealpha=0.94)

# --- PANEL DERECHO: Velocidades articulares en tiempo real ---
ax2.plot(t, qd_deg[:, 0], color="#1f77b4", linewidth=1.5, alpha=0.25)
ax2.plot(t, qd_deg[:, 1], color="#ff7f0e", linewidth=1.5, alpha=0.25)

curva_qd1, = ax2.plot([], [], color="#1f77b4", linewidth=2.6, label="Velocidad Articulación 1 ($\\dot{q}_1$)")
curva_qd2, = ax2.plot([], [], color="#ff7f0e", linewidth=2.6, label="Velocidad Articulación 2 ($\\dot{q}_2$)")
punto_qd1, = ax2.plot([], [], "o", color="#1f77b4", markersize=8, markeredgecolor="black", zorder=6)
punto_qd2, = ax2.plot([], [], "o", color="#ff7f0e", markersize=8, markeredgecolor="black", zorder=6)

ax2.axhline(0, color="black", linestyle="--", linewidth=0.9, alpha=0.6)
ax2.set_title("B) Perfil Suave de Velocidades Articulares (5to orden)", fontsize=11.5, fontweight="bold")
ax2.set_xlabel("Tiempo [s]", fontsize=10.5)
ax2.set_ylabel("Velocidad articular [°/s]", fontsize=10.5)
ax2.set_xlim(0, T)
ax2.set_ylim(-22, 27)
ax2.grid(True, linestyle=":", alpha=0.7)
ax2.legend(loc="upper right", fontsize=8.8, framealpha=0.94)

plt.suptitle("Simulación Dinámica — Trayectoria Articular de 5to Orden y Recorrido Cartesiano",
             fontsize=13, fontweight="bold", y=0.97)
plt.tight_layout(rect=[0, 0, 1, 0.93])

# ==============================================================================
# 3. FUNCIÓN DE ACTUALIZACIÓN POR FOTOGRAMA
# ==============================================================================
def actualizar(frame):
    # Actualizar robot y estela cartesiana
    linea_brazo.set_data([0, x1[frame], x2[frame]], [0, y1[frame], y2[frame]])
    traza_cartesiana.set_data(x2[:frame + 1], y2[:frame + 1])
    punto_efector.set_data([x2[frame]], [y2[frame]])

    # Actualizar curvas de velocidad
    curva_qd1.set_data(t[:frame + 1], qd_deg[:frame + 1, 0])
    curva_qd2.set_data(t[:frame + 1], qd_deg[:frame + 1, 1])
    punto_qd1.set_data([t[frame]], [qd_deg[frame, 0]])
    punto_qd2.set_data([t[frame]], [qd_deg[frame, 1]])

    # Actualizar cuadro de texto
    q1_actual = np.rad2deg(q1[frame])
    q2_actual = np.rad2deg(q2[frame])
    texto_info.set_text(
        f"Tiempo: t = {t[frame]:4.2f} s / {T:.1f} s\n"
        f"Ángulos: q1 = {q1_actual:5.1f}°, q2 = {q2_actual:5.1f}°\n"
        f"Efector: ({x2[frame]:.2f}, {y2[frame]:.2f}) m"
    )

    return linea_brazo, traza_cartesiana, punto_efector, curva_qd1, curva_qd2, punto_qd1, punto_qd2, texto_info

print("=" * 72)
print("  ANIMACIÓN PARTE 4 INICIADA — LISTA PARA GRABAR PANTALLA")
print("  La simulación se repite en bucle continuo. Cierra la ventana para salir.")
print("=" * 72)

anim = FuncAnimation(fig, actualizar, frames=num_frames, interval=40, blit=False, repeat=True)
plt.show()
