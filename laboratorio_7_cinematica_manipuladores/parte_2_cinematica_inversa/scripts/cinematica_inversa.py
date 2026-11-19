import numpy as np

# ==============================================================================
# 1. PARÁMETROS DEL MANIPULADOR 2R Y POSICIÓN OBJETIVO (SECCIÓN 5.3)
# ==============================================================================
L1 = 0.6  # Longitud del eslabón 1 [m]
L2 = 0.4  # Longitud del eslabón 2 [m]

# Posición cartesiana objetivo [m]
xd = 0.5
yd = 0.5

# ==============================================================================
# 2. CÁLCULO ANALÍTICO DE CINEMÁTICA INVERSA
# ==============================================================================
# Cálculo del coseno de q2 mediante ley de cosenos
c2 = (xd**2 + yd**2 - L1**2 - L2**2) / (2 * L1 * L2)

print("=" * 88)
print("  CINEMÁTICA INVERSA - MANIPULADOR PLANO 2R (CÓDIGO BASE - SECCIÓN 5.3)")
print("=" * 88)
print(f"Dimensiones      : L1 = {L1:.2f} m | L2 = {L2:.2f} m")
print(f"Objetivo deseado : Pd = ({xd:.3f}, {yd:.3f}) m  (Distancia radial r = {np.hypot(xd, yd):.4f} m)")
print(f"Factor cos(q2)   : c2 = {c2:.6f}")
print("-" * 88)

if abs(c2) > 1:
    print("Resultado        : [X] Posición no alcanzable (|cos(q2)| > 1)")
    print("=" * 88)
else:
    # Dos soluciones posibles para la segunda articulación
    q2_a = np.arccos(c2)    # Solución 1: q2 > 0 (Codo abajo)
    q2_b = -np.arccos(c2)   # Solución 2: q2 < 0 (Codo arriba)

    soluciones = []
    for q2 in [q2_a, q2_b]:
        q1 = (
            np.arctan2(yd, xd)
            - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))
        )
        soluciones.append([q1, q2])

    # ==========================================================================
    # 3. VERIFICACIÓN MEDIANTE CINEMÁTICA DIRECTA
    # ==========================================================================
    etiquetas = ["Codo abajo (q2 > 0)", "Codo arriba (q2 < 0)"]
    print(f"{'Solución':<23} | {'q1 [°]':>8} | {'q2 [°]':>8} | {'Codo (x1,y1)':>15} | {'Efector (x,y)':>15} | {'Error [m]':>9}")
    print("-" * 88)

    for i, (q1, q2) in enumerate(soluciones):
        # Cinemática directa para verificar
        x1 = L1 * np.cos(q1)
        y1 = L1 * np.sin(q1)
        x = x1 + L2 * np.cos(q1 + q2)
        y = y1 + L2 * np.sin(q1 + q2)

        error = np.hypot(xd - x, yd - y)
        q1_deg, q2_deg = np.rad2deg([q1, q2])

        codo_str = f"({x1:.3f}, {y1:.3f})"
        efec_str = f"({x:.4f}, {y:.4f})"

        print(f"{i+1}. {etiquetas[i]:<20} | {q1_deg:>8.2f} | {q2_deg:>8.2f} | {codo_str:>15} | {efec_str:>15} | {error:>9.2e}")

    print("-" * 88)
    print("Nota: Ambas soluciones alcanzan el mismo punto objetivo (x, y) = (0.5, 0.5) m,")
    print("      pero cambian los ángulos articulares y la posición intermedia del codo.")
    print("=" * 88)
