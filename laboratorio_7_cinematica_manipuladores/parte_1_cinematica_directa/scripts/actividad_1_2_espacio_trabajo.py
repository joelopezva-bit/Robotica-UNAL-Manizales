import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR PLANO 2R
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

# Radios mínimo y máximo del espacio de trabajo ideal
r_min = abs(L1 - L2)
r_max = L1 + L2

# Área de la corona circular alcanzable [m²]
area_trabajo = np.pi * (r_max**2 - r_min**2)
area_inaccesible = np.pi * (r_min**2)

# ==============================================================================
# 2. REPORTE DE MÉTRICAS EN CONSOLA
# ==============================================================================
print("=" * 68)
print("  ACTIVIDAD 1.2: ESPACIO DE TRABAJO DEL MANIPULADOR PLANO 2R")
print("=" * 68)
print(f"Dimensiones de eslabones : L1 = {L1:.2f} m | L2 = {L2:.2f} m")
print(f"Radio mínimo (r_min)     : |L1 - L2| = {r_min:.2f} m (q2 = ±180°)")
print(f"Radio máximo (r_max)     : L1 + L2   = {r_max:.2f} m (q2 = 0°)")
print("-" * 68)
print(f"Área alcanzable (corona) : {area_trabajo:.4f} m²")
print(f"Área central inaccesible : {area_inaccesible:.4f} m²")
print("=" * 68)

# ==============================================================================
# 3. CÁLCULO DE LÍMITES Y REPRESENTACIÓN GRÁFICA
# ==============================================================================
theta = np.linspace(0, 2 * np.pi, 500)

x_ext = r_max * np.cos(theta)
y_ext = r_max * np.sin(theta)

x_int = r_min * np.cos(theta)
y_int = r_min * np.sin(theta)

plt.figure(figsize=(8, 8))

# Sombreado de la corona alcanzable y de la zona muerta central
plt.fill(x_ext, y_ext, color="#1f77b4", alpha=0.14, label="Espacio de trabajo alcanzable")
plt.fill(x_int, y_int, color="#d62728", alpha=0.15, label="Zona central inalcanzable ($r < r_{min}$)")

# Curvas de límite exterior e interior (código base de la guía)
plt.plot(
    x_ext,
    y_ext,
    color="#1f77b4",
    linewidth=2.5,
    label=f"Límite exterior ($r_{{max}} = {r_max:.2f}$ m)"
)
plt.plot(
    x_int,
    y_int,
    color="#d62728",
    linestyle="--",
    linewidth=2.2,
    label=f"Límite interior ($r_{{min}} = {r_min:.2f}$ m)"
)

# Ejes de referencia
plt.axhline(0, color="gray", linestyle=":", linewidth=0.9, alpha=0.7)
plt.axvline(0, color="gray", linestyle=":", linewidth=0.9, alpha=0.7)

# Posturas ilustrativas de alcance máximo (q2=0°) y mínimo (q2=180°)
# 1) Alcance máximo en q1 = 35°, q2 = 0°
q1_ext = np.deg2rad(35)
plt.plot([0, L1 * np.cos(q1_ext), r_max * np.cos(q1_ext)],
         [0, L1 * np.sin(q1_ext), r_max * np.sin(q1_ext)],
         "o-", color="#2ca02c", linewidth=2.2, markersize=6, alpha=0.85,
         label="Postura extendida ($q_2 = 0°$)")

# 2) Alcance mínimo en q1 = -40°, q2 = 180°
q1_int = np.deg2rad(-40)
x1_i, y1_i = L1 * np.cos(q1_int), L1 * np.sin(q1_int)
x2_i, y2_i = r_min * np.cos(q1_int), r_min * np.sin(q1_int)
plt.plot([0, x1_i, x2_i], [0, y1_i, y2_i],
         "s--", color="#ff7f0e", linewidth=2.0, markersize=6, alpha=0.85,
         label="Postura plegada ($q_2 = 180°$)")

# Base fija
plt.scatter([0], [0], color="black", s=90, marker="s", zorder=5, label="Base (0, 0)")

plt.xlabel("X [m]", fontsize=11)
plt.ylabel("Y [m]", fontsize=11)
plt.title("Espacio de trabajo del manipulador 2R ($L_1=0.6$ m, $L_2=0.4$ m)", fontsize=12, fontweight="bold")
plt.axis("equal")
plt.xlim(-1.18, 1.18)
plt.ylim(-1.18, 1.18)
plt.grid(True, linestyle=":", alpha=0.7)
plt.legend(loc="upper right", fontsize=8.5, framealpha=0.95)

# Guardar gráfica automáticamente en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "03_actividad_1_2_espacio_trabajo.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
