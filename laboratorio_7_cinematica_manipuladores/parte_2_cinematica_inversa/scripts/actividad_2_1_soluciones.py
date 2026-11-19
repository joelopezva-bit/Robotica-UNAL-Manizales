import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import ET2

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y PUNTO OBJETIVO (ACTIVIDAD 2.1)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

# Modelo en Robotics Toolbox para verificación cruzada
robot = ET2.R() * ET2.tx(L1) * ET2.R() * ET2.tx(L2)

# Punto objetivo de la Actividad 2.1 [m]
xd, yd = 0.5, 0.5

# ==============================================================================
# 2. CÁLCULO DE LAS SOLUCIONES DE CINEMÁTICA INVERSA
# ==============================================================================
c2 = (xd**2 + yd**2 - L1**2 - L2**2) / (2 * L1 * L2)

if abs(c2) > 1:
    raise ValueError("El punto objetivo está fuera del espacio de trabajo.")

# Dos soluciones posibles para q2
q2_soluciones = [
    ("Solución 1: Codo abajo (q2 > 0)",  np.arccos(c2), "#1f77b4", "-"),
    ("Solución 2: Codo arriba (q2 < 0)", -np.arccos(c2), "#ff7f0e", "--"),
]

print("=" * 94)
print("  ACTIVIDAD 2.1: REGISTRO DE SOLUCIONES DE CINEMÁTICA INVERSA PARA Pd = (0.5, 0.5) m")
print("=" * 94)
print(f"{'Configuración':<32} | {'q1 [°]':>8} | {'q2 [°]':>8} | {'φ [°]':>8} | {'Codo (x1, y1) [m]':>19} | {'Error [m]':>9}")
print("-" * 94)

resultados = []

for nombre, q2, color, estilo in q2_soluciones:
    # Cálculo de q1 según ecuación de la guía
    q1 = np.arctan2(yd, xd) - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))

    # Posiciones articulares analíticas
    x1 = L1 * np.cos(q1)
    y1 = L1 * np.sin(q1)
    x2 = x1 + L2 * np.cos(q1 + q2)
    y2 = y1 + L2 * np.sin(q1 + q2)

    # Verificación con Robotics Toolbox
    T = robot.fkine([q1, q2])
    error = np.hypot(xd - T.t[0], yd - T.t[1])

    q1_deg, q2_deg = np.rad2deg([q1, q2])
    phi_deg = q1_deg + q2_deg
    codo_str = f"({x1:.4f}, {y1:.4f})"

    print(f"{nombre:<32} | {q1_deg:>8.2f} | {q2_deg:>8.2f} | {phi_deg:>8.2f} | {codo_str:>19} | {error:>9.2e}")

    resultados.append({
        "nombre": nombre,
        "corto": "Sol. 1 (Codo abajo)" if q2 > 0 else "Sol. 2 (Codo arriba)",
        "q1_deg": q1_deg,
        "q2_deg": q2_deg,
        "phi_deg": phi_deg,
        "codo": (x1, y1),
        "efector": (x2, y2),
        "color": color,
        "estilo": estilo
    })

print("=" * 94)

# ==============================================================================
# 3. REPRESENTACIÓN GRÁFICA DUAL (POSTURAS + COMPARACIÓN ANGULAR)
# ==============================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.5, 6.5))

# --- PANEL IZQUIERDO: Configuraciones articulares en el plano XY ---
theta = np.linspace(0, 2 * np.pi, 400)
ax1.plot((L1 + L2) * np.cos(theta), (L1 + L2) * np.sin(theta),
         color="gray", linestyle=":", linewidth=1.0, alpha=0.5, label="Límite exterior ($r_{max}=1.0$ m)")
ax1.plot(abs(L1 - L2) * np.cos(theta), abs(L1 - L2) * np.sin(theta),
         color="gray", linestyle="--", linewidth=0.9, alpha=0.4, label="Límite interior ($r_{min}=0.2$ m)")

# Eje de simetría radial desde la base hasta Pd
ax1.plot([0, xd], [0, yd], color="#2ca02c", linestyle="-.", linewidth=1.3, alpha=0.75,
         label=f"Vector radial $\\vec{{r}}$ ($\\theta_d = {np.rad2deg(np.arctan2(yd, xd)):.0f}°$)")

offsets_codo = [(10, -18), (-105, 10)]

for idx, res in enumerate(resultados):
    xc, yc = res["codo"]
    xe, ye = res["efector"]
    ax1.plot([0, xc, xe], [0, yc, ye], linestyle=res["estilo"], color=res["color"],
             linewidth=3.2, label=f"{res['corto']}: $q=({res['q1_deg']:.1f}°, {res['q2_deg']:.1f}°)$", zorder=3 + idx)
    ax1.scatter([xc], [yc], color=res["color"], s=80, edgecolor="white", linewidth=1.0, zorder=5)
    ax1.annotate(
        f"Codo {idx+1}\n({xc:.2f}, {yc:.2f}) m",
        xy=(xc, yc),
        xytext=offsets_codo[idx],
        textcoords="offset points",
        fontsize=8.5,
        fontweight="bold",
        color=res["color"],
        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=res["color"], alpha=0.88)
    )

ax1.scatter([0], [0], color="black", s=100, marker="s", label="Base fija (0, 0)", zorder=6)
ax1.scatter([xd], [yd], color="#d62728", s=150, marker="*", edgecolor="black",
            linewidth=0.8, label=f"Objetivo $P_d = ({xd}, {yd})$ m", zorder=7)

ax1.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
ax1.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
ax1.set_title("A) Configuraciones Articulares en el Espacio Cartesiano", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("X [m]", fontsize=10.5)
ax1.set_ylabel("Y [m]", fontsize=10.5)
ax1.axis("equal")
ax1.set_xlim(-0.35, 1.1)
ax1.set_ylim(-0.35, 1.1)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="lower left", fontsize=8.3, framealpha=0.95)

# --- PANEL DERECHO: Comparación de ángulos articulares y orientación final ---
categorias = ["Articulación $q_1$", "Articulación $q_2$", "Orientación $\\phi = q_1+q_2$"]
vals_sol1 = [resultados[0]["q1_deg"], resultados[0]["q2_deg"], resultados[0]["phi_deg"]]
vals_sol2 = [resultados[1]["q1_deg"], resultados[1]["q2_deg"], resultados[1]["phi_deg"]]

x_pos = np.arange(len(categorias))
ancho = 0.34

barras1 = ax2.bar(x_pos - ancho/2, vals_sol1, width=ancho, color="#1f77b4", edgecolor="black",
                  alpha=0.88, label="Solución 1: Codo abajo ($q_2 > 0$)")
barras2 = ax2.bar(x_pos + ancho/2, vals_sol2, width=ancho, color="#ff7f0e", edgecolor="black",
                  alpha=0.88, label="Solución 2: Codo arriba ($q_2 < 0$)")

ax2.axhline(0, color="black", linewidth=1.0)

for barras in [barras1, barras2]:
    for b in barras:
        h = b.get_height()
        va = "bottom" if h >= 0 else "top"
        desplazamiento = 2.5 if h >= 0 else -3.5
        ax2.annotate(f"{h:.2f}°",
                     xy=(b.get_x() + b.get_width() / 2, h),
                     xytext=(0, desplazamiento),
                     textcoords="offset points",
                     ha="center", va=va, fontsize=9, fontweight="bold")

ax2.set_title("B) Comparación de Variables Articulares y Orientación Final", fontsize=11.5, fontweight="bold")
ax2.set_ylabel("Ángulo [°]", fontsize=10.5)
ax2.set_xticks(x_pos)
ax2.set_xticklabels(categorias, fontsize=10)
ax2.set_ylim(-120, 125)
ax2.grid(True, axis="y", linestyle=":", alpha=0.7)
ax2.legend(loc="upper right", fontsize=8.8, framealpha=0.95)

plt.suptitle("Actividad 2.1 — Soluciones de Cinemática Inversa para $P_d = (0.5, 0.5)$ m",
             fontsize=13, fontweight="bold", y=1.01)
plt.tight_layout()

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "02_actividad_2_1_soluciones.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
