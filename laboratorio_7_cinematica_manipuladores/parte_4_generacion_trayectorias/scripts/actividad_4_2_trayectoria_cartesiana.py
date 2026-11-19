import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox.tools.trajectory import jtraj

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR Y TRAYECTORIA ARTICULAR (ACTIVIDAD 4.2)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

q0 = np.deg2rad([0, 0])
qf = np.deg2rad([60, -45])

T = 5.0
t = np.linspace(0, T, 251)

# Generación de trayectoria articular de quinto orden
traj = jtraj(q0, qf, t)
q = traj.q

q1 = q[:, 0]
q2 = q[:, 1]

# ==============================================================================
# 2. CÁLCULO DE LA TRAYECTORIA CARTESIANA DEL EFECTOR FINAL
# ==============================================================================
x = L1 * np.cos(q1) + L2 * np.cos(q1 + q2)
y = L1 * np.sin(q1) + L2 * np.sin(q1 + q2)

# Segmento recto ideal entre el punto inicial y el punto final
x_recta = np.array([x[0], x[-1]])
y_recta = np.array([y[0], y[-1]])

# Métricas geométricas de comparación
dist_recta = np.hypot(x[-1] - x[0], y[-1] - y[0])
long_arco = np.sum(np.hypot(np.diff(x), np.diff(y)))

# Desviación perpendicular máxima de la trayectoria curva respecto al segmento recto
vec_recta = np.array([x[-1] - x[0], y[-1] - y[0]])
vec_unit = vec_recta / dist_recta
desviaciones = np.abs((x - x[0]) * vec_unit[1] - (y - y[0]) * vec_unit[0])
idx_max_desv = np.argmax(desviaciones)
desv_max = desviaciones[idx_max_desv]

# ==============================================================================
# 3. REPORTE DE RESULTADOS EN CONSOLA
# ==============================================================================
print("=" * 82)
print("  ACTIVIDAD 4.2: COMPARACIÓN ENTRE TRAYECTORIA CARTESIANA Y SEGMENTO RECTO")
print("=" * 82)
print(f"Posición inicial P(0)   : ({x[0]:.4f}, {y[0]:.4f}) m   [q0 = (0°, 0°)]")
print(f"Posición final   P(T)   : ({x[-1]:.4f}, {y[-1]:.4f}) m   [qf = (60°, -45°)]")
print("-" * 82)
print(f"Longitud del segmento recto   : {dist_recta:.4f} m")
print(f"Longitud real recorrida (arco): {long_arco:.4f} m  (+{((long_arco - dist_recta)/dist_recta)*100:.2f}% adicional)")
print(f"Desviación máxima a la recta  : {desv_max:.4f} m  (en t = {t[idx_max_desv]:.2f} s)")
print("=" * 82)

# ==============================================================================
# 4. REPRESENTACIÓN GRÁFICA Y EXPORTACIÓN
# ==============================================================================
plt.figure(figsize=(11.0, 7.6))

# Referencia sutil del límite exterior del espacio de trabajo (r_max = 1.0 m)
theta = np.linspace(0, 2 * np.pi, 400)
plt.plot((L1 + L2) * np.cos(theta), (L1 + L2) * np.sin(theta),
         color="gray", linestyle=":", linewidth=1.0, alpha=0.45,
         label="Límite exterior ($r_{max} = 1.0$ m)")

# Posturas del manipulador en inicio (t=0), mitad (t=T/2) y final (t=T)
posturas = [
    {"idx": 0,   "color": "#2ca02c", "ls": "--", "alpha": 0.55, "label": "Postura inicial ($t=0$ s)"},
    {"idx": 125, "color": "#7f7f7f", "ls": ":",  "alpha": 0.45, "label": "Postura intermedia ($t=2.5$ s)"},
    {"idx": -1,  "color": "#d62728", "ls": "--", "alpha": 0.55, "label": "Postura final ($t=5$ s)"},
]

for p in posturas:
    i = p["idx"]
    xc = L1 * np.cos(q1[i])
    yc = L1 * np.sin(q1[i])
    plt.plot([0, xc, x[i]], [0, yc, y[i]], linestyle=p["ls"], color=p["color"],
             linewidth=2.0, alpha=p["alpha"], label=p["label"], zorder=2)
    plt.scatter([xc], [yc], color=p["color"], s=45, alpha=p["alpha"], zorder=3)

# 1) Trayectoria cartesiana obtenida (curva)
plt.plot(x, y, color="#1f77b4", linewidth=3.0, label="Trayectoria cartesiana (interpolación articular)", zorder=4)

# 2) Segmento recto de comparación
plt.plot(x_recta, y_recta, color="#ff7f0e", linestyle="--", linewidth=2.2,
         label=f"Segmento recto de referencia ($d = {dist_recta:.3f}$ m)", zorder=3)

# Línea indicando la desviación máxima entre ambas trayectorias
# Proyección ortogonal del punto de máxima desviación sobre el segmento recto
proj = ((x[idx_max_desv] - x[0]) * vec_unit[0] + (y[idx_max_desv] - y[0]) * vec_unit[1])
x_proj = x[0] + proj * vec_unit[0]
y_proj = y[0] + proj * vec_unit[1]
plt.plot([x_proj, x[idx_max_desv]], [y_proj, y[idx_max_desv]], color="#9467bd",
         linestyle="-.", linewidth=1.6, label=f"Desviación máxima ({desv_max*100:.1f} cm)", zorder=5)

# Puntos de Inicio, Final y Base
plt.scatter([x[0]], [y[0]], color="#2ca02c", s=110, edgecolor="black", zorder=6,
            label=f"Inicio ({x[0]:.2f}, {y[0]:.2f}) m")
plt.scatter([x[-1]], [y[-1]], color="#d62728", s=110, edgecolor="black", zorder=6,
            label=f"Final ({x[-1]:.2f}, {y[-1]:.2f}) m")
plt.scatter([0], [0], color="black", marker="s", s=95, zorder=7, label="Base fija (0, 0)")

plt.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
plt.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)

plt.xlabel("X [m]", fontsize=11)
plt.ylabel("Y [m]", fontsize=11)
plt.title("Actividad 4.2 — Trayectoria Cartesiana vs. Segmento Recto", fontsize=12.5, fontweight="bold")
plt.axis("equal")
plt.xlim(-0.15, 1.15)
plt.ylim(-0.15, 1.05)
plt.grid(True, linestyle=":", alpha=0.75)
plt.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=9.0, framealpha=0.95)

plt.tight_layout()

# Guardar gráfica automáticamente en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "02_actividad_4_2_trayectoria_cartesiana.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
