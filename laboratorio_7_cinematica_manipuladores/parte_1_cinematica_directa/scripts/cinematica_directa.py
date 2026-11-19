import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import ET2

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR PLANO 2R
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

# Modelo cinemático con transformaciones elementales (ET2)
robot = (
    ET2.R()
    * ET2.tx(L1)
    * ET2.R()
    * ET2.tx(L2)
)

# Configuración articular inicial [rad]
q_deg = [30.0, 45.0]
q = np.deg2rad(q_deg)

# ==============================================================================
# 2. CINEMÁTICA DIRECTA (ROBOTICS TOOLBOX VS. ANALÍTICA)
# ==============================================================================
# Cálculo mediante Robotics Toolbox
T = robot.fkine(q)

# Cálculo analítico de posiciones de las articulaciones
q1, q2 = q
x0, y0 = 0.0, 0.0
x1 = L1 * np.cos(q1)
y1 = L1 * np.sin(q1)
x2 = x1 + L2 * np.cos(q1 + q2)
y2 = y1 + L2 * np.sin(q1 + q2)
phi = q1 + q2  # Orientación total del efector final [rad]

# ==============================================================================
# 3. REPORTE ESTÉTICO EN CONSOLA
# ==============================================================================
print("=" * 65)
print("  CINEMÁTICA DIRECTA - MANIPULADOR PLANO 2R (CÓDIGO BASE)")
print("=" * 65)
print(f"Dimensiones      : L1 = {L1:.2f} m | L2 = {L2:.2f} m")
print(f"Configuración q  : q1 = {q_deg[0]:.1f}° | q2 = {q_deg[1]:.1f}°")
print("-" * 65)
print("Matriz de Transformación Homogénea T (Robotics Toolbox):")
print(T)
print("-" * 65)
print("Verificación de Pose del Efector Final:")
print(f"  • Analítico        -> x = {x2:.4f} m | y = {y2:.4f} m | φ = {np.rad2deg(phi):.2f}°")
print(f"  • Robotics Toolbox -> x = {T.t[0]:.4f} m | y = {T.t[1]:.4f} m | φ = {np.rad2deg(T.theta()):.2f}°")
print("=" * 65)

# ==============================================================================
# 4. REPRESENTACIÓN GRÁFICA Y EXPORTACIÓN
# ==============================================================================
plt.figure(figsize=(7.5, 7.5))

# Ejes de referencia
plt.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.6)
plt.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.6)

# Eslabones y articulaciones
plt.plot(
    [x0, x1, x2],
    [y0, y1, y2],
    "-",
    color="#1f77b4",
    linewidth=3.5,
    label="Eslabones (L1, L2)",
    zorder=2
)
plt.scatter([x0], [y0], color="black", s=90, marker="s", label="Base (0, 0)", zorder=3)
plt.scatter([x1], [y1], color="#ff7f0e", s=80, label=f"Codo ({x1:.2f}, {y1:.2f})", zorder=3)
plt.scatter([x2], [y2], color="#d62728", s=100, label=f"Efector Final ({x2:.3f}, {y2:.3f})", zorder=4)

# Etiquetas en la gráfica
plt.annotate(f"  P1 ({x1:.2f}, {y1:.2f})", (x1, y1), fontsize=9, fontweight="bold", color="#d95f02")
plt.annotate(f"  Efector ({x2:.3f}, {y2:.3f})\n  φ = {np.rad2deg(phi):.1f}°", (x2, y2), fontsize=9, fontweight="bold", color="#b2182b")

plt.xlabel("X [m]", fontsize=11)
plt.ylabel("Y [m]", fontsize=11)
plt.title(f"Manipulador Plano 2R — Configuración Base ($q_1={q_deg[0]:.0f}°$, $q_2={q_deg[1]:.0f}°$)", fontsize=12)
plt.grid(True, linestyle=":", alpha=0.7)
plt.axis("equal")
plt.xlim(-1.1, 1.1)
plt.ylim(-1.1, 1.1)
plt.legend(loc="upper left", framealpha=0.9)

# Guardar gráfica automáticamente en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "01_cinematica_directa_base.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
