import os
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y BARRIDO RADIAL DE PUNTOS OBJETIVO
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

r_min = abs(L1 - L2)  # 0.20 m
r_max = L1 + L2       # 1.00 m

# Desplazamos el punto objetivo Pd a lo largo de un ángulo fijo de 45°
# variando únicamente su distancia radial r desde la base
angulo_rayo = np.deg2rad(45.0)
radios_prueba = [
    {"r": 0.10, "zona": "1. Hueco central (r < r_min)"},
    {"r": 0.20, "zona": "2. Frontera interna (r = r_min)"},
    {"r": 0.65, "zona": "3. Zona intermedia alcanzable"},
    {"r": 1.00, "zona": "4. Frontera externa (r = r_max)"},
    {"r": 1.15, "zona": "5. Fuera de alcance (r > r_max)"},
]

# ==============================================================================
# 2. EVALUACIÓN DEL ALGORITMO DE CINEMÁTICA INVERSA EN CADA REGÍMEN
# ==============================================================================
print("=" * 98)
print("  ANÁLISIS EXTRA PARTE 2: COMPORTAMIENTO DE CINEMÁTICA INVERSA AL VARIAR EL RADIO OBJETIVO (r)")
print("=" * 98)
print(f"Modelo: L1 = {L1:.2f} m, L2 = {L2:.2f} m  |  Rango válido: [{r_min:.2f} m, {r_max:.2f} m]  |  Dirección: 45°")
print("-" * 98)
print(f"{'Régimen evaluado':<31} | {'r [m]':>6} | {'cos(q2)':>9} | {'N° Soluciones':<16} | {'q2 abajo [°]':>12} | {'q2 arriba [°]':>13}")
print("-" * 98)

posturas_validas = []

for item in radios_prueba:
    r = item["r"]
    xd = r * np.cos(angulo_rayo)
    yd = r * np.sin(angulo_rayo)
    c2 = (xd**2 + yd**2 - L1**2 - L2**2) / (2 * L1 * L2)

    if abs(c2) > 1.0 + 1e-9:
        # Fuera del espacio de trabajo
        print(f"{item['zona']:<31} | {r:>6.2f} | {c2:>9.4f} | {'0 (Sin solución)':<16} | {'---':>12} | {'---':>13}")
    else:
        # Ajuste numérico por precisión flotante en las fronteras exactas (|c2| = 1)
        c2_clip = np.clip(c2, -1.0, 1.0)
        q2_abajo = np.arccos(c2_clip)
        q2_arriba = -np.arccos(c2_clip)

        es_frontera = np.isclose(abs(c2), 1.0, atol=1e-7)
        num_sol_txt = "1 (Frontera)" if es_frontera else "2 (Codo ab/arr)"

        print(f"{item['zona']:<31} | {r:>6.2f} | {c2:>9.4f} | {num_sol_txt:<16} | {np.rad2deg(q2_abajo):>12.2f} | {np.rad2deg(q2_arriba):>13.2f}")

        # Guardar postura de codo abajo para dibujarla en el plano XY
        q1_abajo = np.arctan2(yd, xd) - np.arctan2(L2 * np.sin(q2_abajo), L1 + L2 * np.cos(q2_abajo))
        posturas_validas.append({
            "r": r,
            "zona": item["zona"],
            "xd": xd,
            "yd": yd,
            "codo": (L1 * np.cos(q1_abajo), L1 * np.sin(q1_abajo)),
            "q2_deg": np.rad2deg(q2_abajo),
            "es_frontera": es_frontera
        })

print("=" * 98)

# ==============================================================================
# 3. GRÁFICA DUAL: TRANSICIÓN DE POSTURAS (XY) Y BIFURCACIÓN DE SOLUCIONES (q2 vs r)
# ==============================================================================
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6.4))

# --- PANEL IZQUIERDO: Posturas del robot en la frontera interna, media y externa ---
theta = np.linspace(0, 2 * np.pi, 400)
ax1.fill(r_max * np.cos(theta), r_max * np.sin(theta), color="#1f77b4", alpha=0.07)
ax1.fill(r_min * np.cos(theta), r_min * np.sin(theta), color="#d62728", alpha=0.14)
ax1.plot(r_max * np.cos(theta), r_max * np.sin(theta), "k--", linewidth=1.2, alpha=0.6, label="Límite exterior ($r_{max}=1.0$ m)")
ax1.plot(r_min * np.cos(theta), r_min * np.sin(theta), "r--", linewidth=1.2, alpha=0.6, label="Límite interior ($r_{min}=0.2$ m)")

# Línea de barrido radial a 45°
ax1.plot([0, 1.2 * np.cos(angulo_rayo)], [0, 1.2 * np.sin(angulo_rayo)],
         color="gray", linestyle=":", linewidth=1.2, label="Eje de barrido (45°)")

colores_posturas = ["#d62728", "#1f77b4", "#2ca02c"]
for idx, p in enumerate(posturas_validas):
    xc, yc = p["codo"]
    xe, ye = p["xd"], p["yd"]
    c = colores_posturas[idx]
    lbl = f"r = {p['r']:.2f} m ($q_2 = {p['q2_deg']:.0f}°$)"
    ax1.plot([0, xc, xe], [0, yc, ye], "o-", color=c, linewidth=2.8, markersize=6, label=lbl, zorder=3 + idx)

# Marcar también los 2 puntos inalcanzables (r = 0.10 m y r = 1.15 m)
for r_out in [0.10, 1.15]:
    ax1.scatter([r_out * np.cos(angulo_rayo)], [r_out * np.sin(angulo_rayo)],
                color="black", marker="x", s=85, linewidths=2.0, zorder=6)

ax1.scatter([0.10 * np.cos(angulo_rayo)], [0.10 * np.sin(angulo_rayo)],
            color="black", marker="x", s=85, linewidths=2.0, label="Puntos sin solución ($r=0.10, 1.15$ m)")
ax1.scatter([0], [0], color="black", marker="s", s=90, zorder=7, label="Base fija (0,0)")

ax1.set_title("A) Transición física del brazo en las fronteras ($r_{min}$ y $r_{max}$)", fontsize=11, fontweight="bold")
ax1.set_xlabel("X [m]", fontsize=10.5)
ax1.set_ylabel("Y [m]", fontsize=10.5)
ax1.axis("equal")
ax1.set_xlim(-0.25, 1.10)
ax1.set_ylim(-0.25, 1.10)
ax1.grid(True, linestyle=":", alpha=0.7)
ax1.legend(loc="lower right", fontsize=8.0, framealpha=0.94)

# --- PANEL DERECHO: Evolución continua de q2 (codo abajo y arriba) según el radio r ---
r_cont = np.linspace(r_min, r_max, 500)
c2_cont = np.clip((r_cont**2 - L1**2 - L2**2) / (2 * L1 * L2), -1.0, 1.0)
q2_pos_deg = np.rad2deg(np.arccos(c2_cont))
q2_neg_deg = -q2_pos_deg

# Sombreado de zonas prohibidas donde |cos(q2)| > 1
ax2.axvspan(0.0, r_min, color="#d62728", alpha=0.14, label="Sin solución: hueco central ($c_2 < -1$)")
ax2.axvspan(r_max, 1.25, color="#ff7f0e", alpha=0.14, label="Sin solución: fuera de alcance ($c_2 > +1$)")

# Curvas de las dos soluciones
ax2.plot(r_cont, q2_pos_deg, color="#1f77b4", linewidth=2.6, label="Solución 1: Codo abajo ($+q_2$)")
ax2.plot(r_cont, q2_neg_deg, color="#2ca02c", linestyle="--", linewidth=2.6, label="Solución 2: Codo arriba ($-q_2$)")
ax2.axhline(0, color="gray", linestyle=":", linewidth=0.9)

# Puntos de colapso (solución única en las fronteras)
ax2.scatter([r_min, r_min, r_max], [180, -180, 0], color="#d62728", s=85, zorder=5,
            label="Colapso a solución única (fronteras)")

ax2.annotate("Frontera interna (r=0.20 m)\nBrazo plegado ($q_2 = \\pm 180°$)",
             xy=(r_min, 180), xytext=(0.27, 152),
             arrowprops=dict(arrowstyle="->", color="#b2182b", lw=1.2),
             fontsize=8.5, fontweight="bold", color="#b2182b")

ax2.annotate("Frontera externa (r=1.00 m)\nBrazo estirado ($q_2 = 0°$)",
             xy=(r_max, 0), xytext=(0.62, 32),
             arrowprops=dict(arrowstyle="->", color="#b2182b", lw=1.2),
             fontsize=8.5, fontweight="bold", color="#b2182b")

ax2.set_title("B) Bifurcación y colapso de soluciones según la distancia $r$", fontsize=11, fontweight="bold")
ax2.set_xlabel("Distancia radial del objetivo $r = \\sqrt{x_d^2 + y_d^2}$ [m]", fontsize=10.5)
ax2.set_ylabel("Ángulo de la segunda articulación $q_2$ [°]", fontsize=10.5)
ax2.set_xlim(0.0, 1.25)
ax2.set_ylim(-205, 205)
ax2.grid(True, linestyle=":", alpha=0.7)
ax2.legend(loc="lower left", fontsize=8.0, framealpha=0.94)

plt.suptitle("Análisis Extra Parte 2 — Sensibilidad de la Cinemática Inversa frente a los Límites Radiales",
             fontsize=12.5, fontweight="bold", y=0.97)
plt.tight_layout(rect=[0, 0, 1, 0.94])

# Guardar gráfica en ../graficas/
ruta_graficas = os.path.join(os.path.dirname(__file__), "..", "graficas")
os.makedirs(ruta_graficas, exist_ok=True)
ruta_salida = os.path.join(ruta_graficas, "04_actividad_2_extra_barrido_radial.png")
plt.savefig(ruta_salida, dpi=300, bbox_inches="tight")
print(f"\n[OK] Gráfica guardada exitosamente en: {os.path.abspath(ruta_salida)}")

plt.show()
