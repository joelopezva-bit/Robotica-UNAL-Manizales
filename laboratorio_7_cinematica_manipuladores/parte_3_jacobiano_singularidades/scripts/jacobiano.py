import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y CONFIGURACIÓN INICIAL (SECCIÓN 6.3)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

q1 = np.deg2rad(30)
q2 = np.deg2rad(45)

# ==============================================================================
# 2. JACOBIANO DE POSICIÓN Y DETERMINANTE
# ==============================================================================
J = np.array([
    [
        -L1 * np.sin(q1) - L2 * np.sin(q1 + q2),
        -L2 * np.sin(q1 + q2)
    ],
    [
        L1 * np.cos(q1) + L2 * np.cos(q1 + q2),
        L2 * np.cos(q1 + q2)
    ]
])

det_J = np.linalg.det(J)

# ==============================================================================
# 3. REPORTE EN CONSOLA (PUNTOS 1, 2 Y 3 DE LA SECCIÓN 6.4)
# ==============================================================================
print("=" * 74)
print("  PARTE 3: JACOBIANO Y SINGULARIDADES - CÓDIGO BASE (SECCIÓN 6.3)")
print("=" * 74)
print(f"Dimensiones      : L1 = {L1:.2f} m | L2 = {L2:.2f} m")
print(f"Configuración    : q1 = 30.0° | q2 = 45.0°")
print("-" * 74)
print("Jacobiano J(q) [m]:")
print(f"  [ {J[0, 0]:10.6f}   {J[0, 1]:10.6f} ]")
print(f"  [ {J[1, 0]:10.6f}   {J[1, 1]:10.6f} ]")
print("-" * 74)
print(f"Determinante det(J) : {det_J:.6f} m²")
print("-" * 74)
print("Configuraciones donde det(J) = 0 (Singularidades):")
print("  • q2 = -180° -> Brazo totalmente plegado")
print("  • q2 =    0° -> Brazo totalmente extendido")
print("  • q2 = +180° -> Brazo totalmente plegado")
print("=" * 74)

# ==============================================================================
# 4. EVALUACIÓN DEL DETERMINANTE CON q2 Y EXPORTACIÓN DE GRÁFICA
# ==============================================================================
q2_values = np.linspace(-np.pi, np.pi, 400)
det_values = L1 * L2 * np.sin(q2_values)

plt.figure(figsize=(8.5, 5.2))

plt.plot(np.rad2deg(q2_values), det_values, color="#1f77b4", linewidth=2.5,
         label=r"$\det(J) = L_1 L_2 \sin(q_2)$")
plt.axhline(0, color="black", linestyle="--", linewidth=1.1,
            label=r"$\det(J) = 0$ (Singularidad)")

# Marcar los puntos donde el determinante se anula
plt.scatter([-180, 0, 180], [0, 0, 0], color="#d62728", s=85, zorder=5,
            label=r"Puntos singulares ($q_2 = -180°, 0°, 180°$)")

# Marcar el punto evaluado (q2 = 45°)
plt.scatter([45], [det_J], color="#2ca02c", s=90, marker="D", edgecolor="black", zorder=6,
            label=f"Punto evaluado ($q_2 = 45°$, det = {det_J:.3f} m²)")

plt.xlabel("q2 [°]", fontsize=11)
plt.ylabel("Determinante del jacobiano [m²]", fontsize=11)
plt.title("Singularidades del manipulador 2R", fontsize=12, fontweight="bold")
plt.xticks(np.arange(-180, 181, 45))
plt.grid(True, linestyle=":", alpha=0.75)
plt.legend(loc="upper left", fontsize=8.8, framealpha=0.95)
plt.tight_layout()

# Guardar gráfica automáticamente en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "01_jacobiano_determinante_base.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada en: {os.path.abspath(ruta_salida)}")

plt.show()
