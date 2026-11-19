import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import ET2

# ==============================================================================
# 1. PARÁMETROS Y MODELO CINEMÁTICO DEL MANIPULADOR 2R
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

robot = (
    ET2.R()
    * ET2.tx(L1)
    * ET2.R()
    * ET2.tx(L2)
)

# Configuraciones articulares solicitadas en la Actividad 1.1 [q1, q2] en grados
configuraciones = [
    {"nombre": "A", "q_deg": [0.0, 0.0],   "color": "#1f77b4", "offset": (8, 8)},
    {"nombre": "B", "q_deg": [30.0, 45.0], "color": "#ff7f0e", "offset": (10, -20)},
    {"nombre": "C", "q_deg": [60.0, -30.0],"color": "#2ca02c", "offset": (10, 12)},
    {"nombre": "D", "q_deg": [90.0, 90.0], "color": "#d62728", "offset": (-110, 10)},
]

# ==============================================================================
# 2. CÁLCULO Y REGISTRO EN CONSOLA
# ==============================================================================
print("=" * 82)
print("  ACTIVIDAD 1.1: CONFIGURACIONES ARTICULARES DEL MANIPULADOR PLANO 2R")
print("=" * 82)
print(f"{'Config':<8} | {'q1 [°]':>7} | {'q2 [°]':>7} | {'x [m]':>9} | {'y [m]':>9} | {'φ [°]':>8} | {'Error RTB':>10}")
print("-" * 82)

resultados = []

for cfg in configuraciones:
    nombre = cfg["nombre"]
    q1_deg, q2_deg = cfg["q_deg"]
    q = np.deg2rad([q1_deg, q2_deg])
    q1, q2 = q

    # Cinemática directa con Robotics Toolbox
    T = robot.fkine(q)
    x_rtb, y_rtb = T.t[0], T.t[1]
    phi_rtb_deg = np.rad2deg(np.arctan2(T.R[1, 0], T.R[0, 0]))

    # Cinemática directa analítica (articulación intermedia y efector final)
    x0, y0 = 0.0, 0.0
    x1 = L1 * np.cos(q1)
    y1 = L1 * np.sin(q1)
    x2 = x1 + L2 * np.cos(q1 + q2)
    y2 = y1 + L2 * np.sin(q1 + q2)
    phi_deg = q1_deg + q2_deg

    # Diferencia numérica entre Toolbox y analítica
    error_num = np.hypot(x2 - x_rtb, y2 - y_rtb)

    print(f"  {nombre:<6} | {q1_deg:>7.1f} | {q2_deg:>7.1f} | {x2:>9.4f} | {y2:>9.4f} | {phi_deg:>8.2f} | {error_num:>10.2e}")

    resultados.append({
        **cfg,
        "puntos": ([x0, x1, x2], [y0, y1, y2]),
        "efector": (x2, y2),
        "phi_deg": phi_deg,
        "T": T
    })

print("=" * 82)
print("\nMATRICES DE TRANSFORMACIÓN HOMOGÉNEA T ∈ SE(2) POR CONFIGURACIÓN:")
for res in resultados:
    print(f"\n--- Configuración {res['nombre']} (q1 = {res['q_deg'][0]:.0f}°, q2 = {res['q_deg'][1]:.0f}°) ---")
    print(res["T"])

# ==============================================================================
# 3. REPRESENTACIÓN GRÁFICA CONJUNTA Y EXPORTACIÓN
# ==============================================================================
plt.figure(figsize=(8.5, 8.5))

# Referencia sutil de alcance máximo (L1 + L2 = 1.0 m)
theta_ref = np.linspace(0, 2 * np.pi, 300)
plt.plot((L1 + L2) * np.cos(theta_ref), (L1 + L2) * np.sin(theta_ref),
         color="gray", linestyle=":", linewidth=1.0, alpha=0.5, label="Alcance máximo ($r_{max}=1.0$ m)")

# Ejes coordenados
plt.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
plt.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)

# Dibujar las 4 configuraciones en la misma figura
for res in resultados:
    xs, ys = res["puntos"]
    xe, ye = res["efector"]
    q1_d, q2_d = res["q_deg"]
    color = res["color"]

    etiqueta = f"Config {res['nombre']}: $q=({q1_d:.0f}°, {q2_d:.0f}°)$ → $({xe:.2f}, {ye:.2f})$ m, $\\phi={res['phi_deg']:.0f}°$"

    # Eslabones
    plt.plot(xs, ys, "-", color=color, linewidth=3.2, alpha=0.9, label=etiqueta, zorder=3)
    # Articulación del codo
    plt.scatter([xs[1]], [ys[1]], color=color, s=55, edgecolor="white", linewidth=1.0, zorder=4)
    # Efector final
    plt.scatter([xe], [ye], color=color, s=95, marker="D", edgecolor="black", linewidth=0.8, zorder=5)

    # Anotación en el gráfico
    plt.annotate(
        f"{res['nombre']} ({xe:.2f}, {ye:.2f})\nφ={res['phi_deg']:.0f}°",
        xy=(xe, ye),
        xytext=res["offset"],
        textcoords="offset points",
        fontsize=8.5,
        fontweight="bold",
        color=color,
        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=color, alpha=0.85)
    )

# Base fija del robot
plt.scatter([0], [0], color="black", s=110, marker="s", label="Base fija (0, 0)", zorder=6)

plt.xlabel("X [m]", fontsize=11)
plt.ylabel("Y [m]", fontsize=11)
plt.title("Actividad 1.1 — Configuraciones Articulares del Manipulador 2R", fontsize=12.5, fontweight="bold")
plt.grid(True, linestyle=":", alpha=0.7)
plt.axis("equal")
plt.xlim(-1.15, 1.35)
plt.ylim(-1.15, 1.25)
plt.legend(loc="lower left", fontsize=8.8, framealpha=0.95)

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "02_actividad_1_1_configuraciones.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
