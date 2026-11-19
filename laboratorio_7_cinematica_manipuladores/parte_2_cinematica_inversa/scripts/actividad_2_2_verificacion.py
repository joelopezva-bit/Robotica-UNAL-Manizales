import os
import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import ET2

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y PUNTOS OBJETIVO (ACTIVIDAD 2.2)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

r_min = abs(L1 - L2)  # 0.20 m
r_max = L1 + L2       # 1.00 m

# Modelo cinemático en Robotics Toolbox para verificación cruzada
robot = ET2.R() * ET2.tx(L1) * ET2.R() * ET2.tx(L2)

# Puntos definidos en la tabla de la Actividad 2.2
puntos_objetivo = [
    {"nombre": "A", "xd": 0.50, "yd": 0.50, "color": "#1f77b4"},
    {"nombre": "B", "xd": 0.95, "yd": 0.10, "color": "#2ca02c"},
    {"nombre": "C", "xd": 1.20, "yd": 0.20, "color": "#d62728"},
]

# ==============================================================================
# 2. EVALUACIÓN DE ALCANZABILIDAD Y ERROR DE POSICIONAMIENTO
# ==============================================================================
print("=" * 102)
print("  ACTIVIDAD 2.2: VERIFICACIÓN DE ALCANZABILIDAD Y ERROR DE POSICIONAMIENTO (ep)")
print("=" * 102)
print(f"Límites del espacio de trabajo: r_min = {r_min:.2f} m | r_max = {r_max:.2f} m")
print("-" * 102)
print(f"{'Punto':<6} | {'Pd (xd, yd) [m]':<16} | {'Radio r [m]':>11} | {'cos(q2)':>9} | {'Estado':<14} | {'Solución / Postura':<20} | {'Error ep [m]':>12}")
print("-" * 102)

resultados = []

for p in puntos_objetivo:
    nombre = p["nombre"]
    xd, yd = p["xd"], p["yd"]
    r = np.hypot(xd, yd)
    c2 = (xd**2 + yd**2 - L1**2 - L2**2) / (2 * L1 * L2)

    pd_str = f"({xd:.2f}, {yd:.2f})"

    if abs(c2) <= 1.0:
        # Punto alcanzable: existen 2 soluciones (Codo abajo y Codo arriba)
        alcanzable = True
        sols = []
        etiquetas = ["Codo abajo (q2>0)", "Codo arriba (q2<0)"]

        for idx, q2 in enumerate([np.arccos(c2), -np.arccos(c2)]):
            q1 = np.arctan2(yd, xd) - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))

            # Verificación con Robotics Toolbox
            T = robot.fkine([q1, q2])
            x_ver, y_ver = T.t[0], T.t[1]

            # Error de posicionamiento ep = sqrt((xd - x)^2 + (yd - y)^2)
            ep = np.sqrt((xd - x_ver)**2 + (yd - y_ver)**2)

            x1, y1 = L1 * np.cos(q1), L1 * np.sin(q1)
            sols.append({
                "etiqueta": etiquetas[idx],
                "q1_deg": np.rad2deg(q1),
                "q2_deg": np.rad2deg(q2),
                "codo": (x1, y1),
                "efector": (x_ver, y_ver),
                "ep": ep
            })

            print(f"  {nombre:<4} | {pd_str:<16} | {r:>11.4f} | {c2:>9.4f} | {'ALCANZABLE':<14} | {etiquetas[idx]:<20} | {ep:>12.2e}")

        resultados.append({**p, "r": r, "c2": c2, "alcanzable": True, "sols": sols})

    else:
        # Punto fuera del espacio de trabajo (|cos(q2)| > 1)
        alcanzable = False
        # Postura saturada: brazo totalmente extendido (q2 = 0) apuntando hacia Pd
        q1_sat = np.arctan2(yd, xd)
        q2_sat = 0.0
        T_sat = robot.fkine([q1_sat, q2_sat])
        x_sat, y_sat = T_sat.t[0], T_sat.t[1]
        ep_min = np.sqrt((xd - x_sat)**2 + (yd - y_sat)**2)

        print(f"  {nombre:<4} | {pd_str:<16} | {r:>11.4f} | {c2:>9.4f} | {'NO ALCANZABLE':<14} | {'Brazo al límite':<20} | {ep_min:>12.4f}")

        resultados.append({
            **p,
            "r": r,
            "c2": c2,
            "alcanzable": False,
            "sat": {
                "q1_deg": np.rad2deg(q1_sat),
                "codo": (L1 * np.cos(q1_sat), L1 * np.sin(q1_sat)),
                "efector": (x_sat, y_sat),
                "ep": ep_min
            }
        })

print("=" * 102)

# ==============================================================================
# 3. VISUALIZACIÓN DUAL: ESPACIO CARTESIANO Y CRITERIO DE ALCANCE RADIAL
# ==============================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6.6))

# --- PANEL IZQUIERDO: Espacio de trabajo, configuraciones y error en Punto C ---
theta = np.linspace(0, 2 * np.pi, 400)
ax1.fill(r_max * np.cos(theta), r_max * np.sin(theta), color="#1f77b4", alpha=0.07)
ax1.fill(r_min * np.cos(theta), r_min * np.sin(theta), color="#7f7f7f", alpha=0.14)
ax1.plot(r_max * np.cos(theta), r_max * np.sin(theta), "k--", linewidth=1.3, alpha=0.65,
         label=f"Límite exterior ($r_{{max}} = {r_max:.2f}$ m)")
ax1.plot(r_min * np.cos(theta), r_min * np.sin(theta), "k:", linewidth=1.2, alpha=0.65,
         label=f"Límite interior ($r_{{min}} = {r_min:.2f}$ m)")

for res in resultados:
    xd, yd = res["xd"], res["yd"]
    color = res["color"]
    nombre = res["nombre"]

    if res["alcanzable"]:
        # Dibujar ambas configuraciones (Codo abajo sólida, Codo arriba punteada)
        estilos = ["-", "--"]
        for i, s in enumerate(res["sols"]):
            xc, yc = s["codo"]
            xe, ye = s["efector"]
            lbl = f"Punto {nombre} ({xd}, {yd}): Sol. 1 y 2 ($e_p \\approx 0$)" if i == 0 else None
            ax1.plot([0, xc, xe], [0, yc, ye], linestyle=estilos[i], color=color,
                     linewidth=2.6, alpha=0.88, label=lbl, zorder=3)
            ax1.scatter([xc], [yc], color=color, s=55, edgecolor="white", zorder=4)

        ax1.scatter([xd], [yd], color=color, s=110, marker="*", edgecolor="black", zorder=6)
        offset_txt = (-38, 12) if nombre == "A" else (-20, 14)
        ax1.annotate(f"Punto {nombre}\n({xd}, {yd}) m", (xd, yd),
                     xytext=offset_txt, textcoords="offset points",
                     fontsize=9, fontweight="bold", color=color)
    else:
        # Dibujar intento al límite máximo y la brecha de error ep hacia el Punto C
        sat = res["sat"]
        xc, yc = sat["codo"]
        xe, ye = sat["efector"]
        ax1.plot([0, xc, xe], [0, yc, ye], "-", color=color, linewidth=2.8,
                 label=f"Punto {nombre} ({xd}, {yd}): Inalcanzable ($e_p = {sat['ep']:.3f}$ m)", zorder=3)
        ax1.scatter([xc, xe], [yc, ye], color=color, s=60, edgecolor="white", zorder=4)

        # Línea punteada representando el error físico ep que falta para llegar a C
        ax1.plot([xe, xd], [ye, yd], linestyle=":", color="#d62728", linewidth=2.4, zorder=5)
        ax1.scatter([xd], [yd], color="#d62728", s=110, marker="X", edgecolor="black", zorder=6)
        ax1.annotate(f"Punto {nombre} ({xd}, {yd}) m\n[Fuera de alcance: $e_p={sat['ep']:.3f}$ m]",
                     (xd, yd), xytext=(-95, 16), textcoords="offset points",
                     fontsize=8.8, fontweight="bold", color="#b2182b",
                     bbox=dict(boxstyle="round,pad=0.25", fc="#fff5f5", ec="#d62728", alpha=0.92))

ax1.scatter([0], [0], color="black", s=95, marker="s", label="Base fija (0, 0)", zorder=7)
ax1.axhline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
ax1.axvline(0, color="gray", linestyle="--", linewidth=0.7, alpha=0.5)
ax1.set_title("A) Verificación Geométrica y Alcance en el Plano XY", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("X [m]", fontsize=10.5)
ax1.set_ylabel("Y [m]", fontsize=10.5)
ax1.axis("equal")
ax1.set_xlim(-0.35, 1.40)
ax1.set_ylim(-0.45, 1.15)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="lower left", fontsize=8.3, framealpha=0.95)

# --- PANEL DERECHO: Comparación de distancia radial r vs. zona permitida ---
nombres_pts = [f"Punto {r['nombre']}\n({r['xd']}, {r['yd']}) m" for r in resultados]
radios_pts = [r["r"] for r in resultados]
colores_pts = [r["color"] for r in resultados]

# Franja verde indicando la región radial alcanzable [r_min, r_max]
ax2.axhspan(r_min, r_max, color="#2ca02c", alpha=0.14, label=f"Franja alcanzable ($0.20\ \\leq r \\leq 1.00\$)")
ax2.axhline(r_max, color="#d62728", linestyle="--", linewidth=1.8, label=f"Alcance máximo $r_{{max}} = {r_max:.2f}$ m")
ax2.axhline(r_min, color="#7f7f7f", linestyle="-.", linewidth=1.5, label=f"Alcance mínimo $r_{{min}} = {r_min:.2f}$ m")

barras = ax2.bar(nombres_pts, radios_pts, width=0.45, color=colores_pts, edgecolor="black", alpha=0.88, zorder=3)

for b, res in zip(barras, resultados):
    h = b.get_height()
    estado_txt = "Alcanzable" if res["alcanzable"] else "Fuera de rango"
    ax2.annotate(f"r = {h:.4f} m\n({estado_txt})",
                 xy=(b.get_x() + b.get_width() / 2, h),
                 xytext=(0, 5), textcoords="offset points",
                 ha="center", va="bottom", fontsize=9, fontweight="bold")

ax2.set_title("B) Evaluación del Radio Objetivo $r = \\sqrt{x_d^2 + y_d^2}$", fontsize=11.5, fontweight="bold")
ax2.set_ylabel("Distancia radial desde la base [m]", fontsize=10.5)
ax2.set_ylim(0, 1.45)
ax2.grid(True, axis="y", linestyle=":", alpha=0.7)
ax2.legend(loc="upper left", fontsize=8.5, framealpha=0.95)

plt.suptitle("Actividad 2.2 — Verificación de Soluciones y Error de Posicionamiento ($e_p$)",
             fontsize=13, fontweight="bold", y=1.01)
plt.tight_layout()

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "03_actividad_2_2_verificacion.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
