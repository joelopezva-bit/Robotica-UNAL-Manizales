import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. CASOS DE PRUEBA: VARIACIÓN DE LONGITUDES DE ESLABONES (L1 y L2)
# ==============================================================================
# Mantenemos el alcance máximo constante (L1 + L2 = 1.0 m) para comparar
# cómo cambia la zona central inalcanzable al modificar la proporción.
casos = [
    {
        "titulo": "Caso 1: Modelo de la guía\n($L_1 = 0.6$ m, $L_2 = 0.4$ m)",
        "nombre_tabla": "1. Modelo base (guía)",
        "L1": 0.6,
        "L2": 0.4,
        "color": "#1f77b4",
        "nota": "Zona inalcanzable moderada"
    },
    {
        "titulo": "Caso 2: Eslabones iguales\n($L_1 = 0.5$ m, $L_2 = 0.5$ m)",
        "nombre_tabla": "2. Eslabones iguales",
        "L1": 0.5,
        "L2": 0.5,
        "color": "#d62728",
        "nota": "r_min = 0 (posible auto-colisión)"
    },
    {
        "titulo": "Caso 3: Segundo eslabón más largo\n($L_1 = 0.3$ m, $L_2 = 0.7$ m)",
        "nombre_tabla": "3. L2 mayor que L1",
        "L1": 0.3,
        "L2": 0.7,
        "color": "#2ca02c",
        "nota": "Aumenta el agujero central"
    }
]

# ==============================================================================
# 2. CÁLCULO Y TABLA COMPARATIVA EN CONSOLA
# ==============================================================================
print("=" * 92)
print("  ANÁLISIS EXTRA PARTE 1: EFECTO DE LA PROPORCIÓN DE ESLABONES EN EL ESPACIO DE TRABAJO")
print("=" * 92)
print(f"{'Caso evaluado':<24} | {'L1 [m]':>6} | {'L2 [m]':>6} | {'r_min [m]':>9} | {'r_max [m]':>9} | {'Área útil [m²]':>14} | {'Comportamiento'}")
print("-" * 92)

for c in casos:
    L1, L2 = c["L1"], c["L2"]
    r_min = abs(L1 - L2)
    r_max = L1 + L2
    area_util = np.pi * (r_max**2 - r_min**2)
    c["r_min"] = r_min
    c["r_max"] = r_max
    c["area_util"] = area_util

    print(f"{c['nombre_tabla']:<24} | {L1:>6.2f} | {L2:>6.2f} | {r_min:>9.2f} | {r_max:>9.2f} | {area_util:>14.4f} | {c['nota']}")

print("=" * 92)

# ==============================================================================
# 3. GRÁFICA COMPARATIVA (1x3) CON POSTURA PLEGADA DE REFERENCIA
# ==============================================================================
theta = np.linspace(0, 2 * np.pi, 400)
fig, axes = plt.subplots(1, 3, figsize=(16, 5.5))

# Usamos una postura totalmente plegada (q1 = 45°, q2 = 180°) para ver
# físicamente hasta dónde logra acercarse el efector final hacia la base.
q1_ref = np.deg2rad(45)
q2_ref = np.deg2rad(180)

for ax, c in zip(axes, casos):
    L1, L2 = c["L1"], c["L2"]
    r_min, r_max = c["r_min"], c["r_max"]
    color = c["color"]

    # Límite exterior e interior
    x_ext, y_ext = r_max * np.cos(theta), r_max * np.sin(theta)
    ax.fill(x_ext, y_ext, color=color, alpha=0.14, label="Espacio alcanzable")
    ax.plot(x_ext, y_ext, color=color, linewidth=2.2, label=f"$r_{{max}} = {r_max:.2f}$ m")

    if r_min > 0:
        x_int, y_int = r_min * np.cos(theta), r_min * np.sin(theta)
        ax.fill(x_int, y_int, color="#7f7f7f", alpha=0.22, label="Zona inalcanzable")
        ax.plot(x_int, y_int, color="#4d4d4d", linestyle="--", linewidth=1.8, label=f"$r_{{min}} = {r_min:.2f}$ m")
    else:
        ax.scatter([0], [0], color="red", s=130, marker="x", linewidths=2.5, zorder=6,
                   label="$r_{min} = 0.00$ m (sin hueco)")

    # Dibujar el manipulador 2R completamente plegado (q2 = 180°)
    x1 = L1 * np.cos(q1_ref)
    y1 = L1 * np.sin(q1_ref)
    x2 = x1 + L2 * np.cos(q1_ref + q2_ref)
    y2 = y1 + L2 * np.sin(q1_ref + q2_ref)

    ax.plot([0, x1, x2], [0, y1, y2], "o-", color="#222222", linewidth=2.5, markersize=6,
            label="Brazo plegado ($q_2=180°$)", zorder=4)
    ax.scatter([x2], [y2], color="#ff7f0e", edgecolor="black", s=85, zorder=5, label="Efector final")
    ax.scatter([0], [0], color="black", marker="s", s=80, zorder=5, label="Base (0,0)")

    ax.axhline(0, color="gray", linestyle=":", linewidth=0.8, alpha=0.6)
    ax.axvline(0, color="gray", linestyle=":", linewidth=0.8, alpha=0.6)
    ax.set_title(c["titulo"], fontsize=11, fontweight="bold")
    ax.set_xlabel("X [m]", fontsize=10)
    ax.set_ylabel("Y [m]", fontsize=10)
    ax.axis("equal")
    ax.set_xlim(-1.15, 1.15)
    ax.set_ylim(-1.15, 1.15)
    ax.grid(True, linestyle=":", alpha=0.7)
    ax.legend(loc="lower left", fontsize=8, framealpha=0.92)

plt.suptitle("Influencia de la proporción entre $L_1$ y $L_2$ en el espacio de trabajo del manipulador 2R",
             fontsize=12.5, fontweight="bold", y=1.02)
plt.tight_layout()

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "04_actividad_1_extra_proporcion_eslabones.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada en: {os.path.abspath(ruta_salida)}")

plt.show()
