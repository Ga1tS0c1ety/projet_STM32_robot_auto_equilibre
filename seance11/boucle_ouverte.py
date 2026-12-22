import numpy as np
import matplotlib.pyplot as plt

# Paramètres physiques
g = 9.81
l = 0.15

# Paramètres de simulation
dt = 0.001
duree = 2.0

# Conditions initiales
theta = np.radians(5.0)
omega = 0.0
t = 0.0

# Historique des mesures
temps = [t]
angles = [theta]
vitesses = [omega]

# Simulation
while t < duree and abs(theta) < np.pi / 2:

    # Accélération angulaire
    alpha = (g / l) * np.sin(theta)

    # Intégration de la vitesse angulaire
    omega += alpha * dt

    # Intégration de la position angulaire
    theta += omega * dt

    # Mise à jour du temps
    t += dt

    # Enregistrement
    temps.append(t)
    angles.append(theta)
    vitesses.append(omega)

# Résultats
print(f"Longueur       : {l * 100:.1f} cm")
print(f"Angle initial  : {np.degrees(angles[0]):.2f} deg")
print(f"Angle final    : {np.degrees(theta):.2f} deg")
print(f"Vitesse finale : {omega:.2f} rad/s")

if abs(theta) >= np.pi / 2:
    print(f"Temps de chute : {t:.3f} s")
else:
    print("Seuil de chute non atteint")

# Visualisation
fig, axes = plt.subplots(2, 1, figsize=(10, 7))

axes[0].plot(temps, np.degrees(angles))
axes[0].set_ylabel("Angle (deg)")
axes[0].set_title("Pendule inverse - Boucle ouverte")
axes[0].grid(True)

axes[1].plot(temps, vitesses, color="orange")
axes[1].set_xlabel("Temps (s)")
axes[1].set_ylabel("Vitesse angulaire (rad/s)")
axes[1].grid(True)

plt.tight_layout()
plt.show()