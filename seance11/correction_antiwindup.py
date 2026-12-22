#!/usr/bin/env python3
"""Séance 11 — Pendule inversé, PID avec saturation et anti-windup.

Dépendances : numpy, matplotlib.
Exemples : python anti_windup.py
           python anti_windup.py --anti-windup
           python anti_windup.py --angle 8.6 --anti-windup
"""
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle

# ============================================================
# 1. Paramètres physiques et numériques
# ============================================================
G = 9.81           # m/s²
L = 0.15           # distance pivot - centre de gravité (m)
DT = 0.001         # pas de simulation (s)
DUREE = 8.0        # durée maximale (s)
THETA_INIT = 8.5   # degrés
KP = 15.0          # m/s²/rad (commande en accélération)


# ============================================================
# 2. Simulation : Euler semi-implicite
# ============================================================
def simuler(kp, kd, ki, biais, debut, amax, angle_initial, anti_windup):
    theta = np.radians(angle_initial)
    omega = x = v = integrale = 0.0
    historique = []

    for k in range(round(DUREE / DT) + 1):
        t = k * DT
        # Le biais représente une perte constante d'accélération
        # introduite dans l'actionnement à partir de debut.
        perturbation = -biais if t >= debut else 0.0
        commande = kp * theta + kd * omega + ki * integrale
        # Saturation de l’accélération réelle, après ajout du biais.
        demande = commande + perturbation
        a = np.clip(demande, -amax, amax)
        historique.append((t, theta, omega, commande, x, v,
                           integrale, a, perturbation))
        if abs(theta) >= np.pi / 2 or k == round(DUREE / DT):
            break

        # Euler semi-implicite, pas de 1 ms.
        alpha = (G * np.sin(theta) - a * np.cos(theta)) / L
        # Clamping : inhiber I uniquement s’il aggrave la saturation.
        aggrave = (demande >= amax and theta > 0) or (demande <= -amax and theta < 0)
        if not (anti_windup and aggrave):
            integrale += theta * DT
        omega += alpha * DT
        theta += omega * DT
        v += a * DT
        x += v * DT

    return np.array(historique).T


# ============================================================
# 3. Affichage des résultats et animation
# ============================================================
def visualiser(data, kp, kd, ki, debut, amax, anti_windup, animer=True, fps=60):
    t, theta, omega, commande, x, v, integrale, a, perturbation = data
    angle = np.degrees(theta)

    fig = plt.figure(figsize=(13, 8), layout="constrained")
    mode = "AVEC anti-windup" if anti_windup else "SANS anti-windup"
    fig.suptitle(f"STM32 — Séance 11 | {mode} | a max = {amax:g} m/s² | Ki = {ki:g}",
                 fontsize=16, fontweight="bold")
    gs = fig.add_gridspec(4, 2, width_ratios=[1.05, 1.2])
    ax_robot = fig.add_subplot(gs[:, 0])
    axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]

    # Quatre courbes, avec repères synchronisés sur l'animation.
    courbes = [
        (angle, "Angle (°)", "#2563eb"),
        (omega, "Vitesse (rad/s)", "#ea580c"),
        (commande, "Commande (m/s²)", "#059669"),
        (v, "Vitesse base (m/s)", "#9333ea"),
    ]
    marqueurs = []
    for ax, (y, label, couleur) in zip(axes, courbes):
        ax.plot(t, y, color=couleur, lw=2)
        ax.axhline(0, color="gray", lw=0.8, ls="--")
        ax.set_ylabel(label)
        ax.set_xlim(0, max(t[-1], DT))
        ax.grid(alpha=0.2)
        if debut <= t[-1] and np.any(perturbation):
            ax.axvline(debut, color="#dc2626", ls="--", lw=1.2, alpha=0.7)
        curseur = ax.axvline(0, color="#475569", lw=1, ls=":")
        point, = ax.plot([t[0]], [y[0]], "o", color=couleur, ms=6)
        marqueurs.append((curseur, point, y))
    axes[2].plot(t, kp * theta, "--", color="#2563eb", alpha=0.75, label="P")
    axes[2].plot(t, kd * omega, "--", color="#ea580c", alpha=0.75, label="D")
    axes[2].plot(t, ki * integrale, "--", color="#9333ea", alpha=0.85, label="I")
    axes[2].plot(t, a, ":", color="#0f172a", lw=1.5, label="a réelle")
    axes[2].lines[0].set_label("P + I + D")
    axes[2].axhline(amax, color="#dc2626", ls="--", lw=1.2, label="Limites")
    axes[2].axhline(-amax, color="#dc2626", ls="--", lw=1.2)
    sature = np.abs(commande + perturbation) > amax
    for ax in axes:
        ax.fill_between(t, 0, 1, where=sature, transform=ax.get_xaxis_transform(),
                        color="#f59e0b", alpha=0.16, linewidth=0)
    axes[2].legend(loc="best", ncol=3, fontsize=8)
    axes[-1].set_xlabel("Temps (s)")

    # Géométrie simplifiée du robot : pivot au centre de la roue,
    # centre de gravité à une distance L du pivot.
    r = 0.028
    y_pivot = r
    # Caméra embarquée : la base reste centrée ; des repères du sol
    # défilent selon la position absolue, affichée en temps réel.
    x_cg = L * np.sin(theta)
    y_cg = y_pivot + L * np.cos(theta)
    ax_robot.set_aspect("equal", adjustable="box")
    ax_robot.set_xlim(-0.22, 0.22)
    ax_robot.set_ylim(-0.04, y_pivot + L + 0.17)
    ax_robot.axhline(0, color="#64748b", lw=2)
    ax_robot.set_xlabel("Position relative à la base (m)")
    ax_robot.set_ylabel("Hauteur (m)")
    ax_robot.set_title("Vue latérale · caméra de suivi")
    ax_robot.grid(alpha=0.15)
    sol, = ax_robot.plot([], [], "|", color="#64748b", ms=11)
    fig.text(0.02, 0.015, "Espace : pause / reprise · zones orange : saturation", fontsize=9)

    roue = Circle((x[0], y_pivot), r, fc="#334155", ec="#0f172a", lw=1.5)
    ax_robot.add_patch(roue)
    moyeu = Circle((x[0], y_pivot), 0.008, fc="#cbd5e1", ec="none", zorder=5)
    ax_robot.add_patch(moyeu)
    rayon, = ax_robot.plot([], [], color="#cbd5e1", lw=2, zorder=4)
    tige, = ax_robot.plot([], [], lw=7, color="#64748b", solid_capstyle="round", zorder=3)
    masse, = ax_robot.plot([], [], "o", color="#f59e0b", ms=13, zorder=6)
    verticale, = ax_robot.plot([], [], "--", color="#94a3b8", lw=1)
    fleche = ax_robot.annotate("", xy=(0, 0), xytext=(0, 0),
        arrowprops=dict(arrowstyle="->", color="#059669", lw=2.5))
    info = ax_robot.text(0.02, 0.98, "", transform=ax_robot.transAxes,
                         va="top", fontsize=10,
                         bbox=dict(boxstyle="round,pad=0.4", fc="white",
                                   ec="#cbd5e1", alpha=0.91))

    # Échantillonnage de l'animation indépendant de la simulation (1 ms).
    # À 60 i/s, les indices avancent alternativement de 16 ou 17 pas.
    indices = np.unique(np.rint(
        np.arange(0, t[-1], 1.0 / fps) / DT
    ).astype(int).clip(0, len(t) - 1)).tolist()
    if not indices or indices[-1] != len(t) - 1:
        indices.append(len(t) - 1)

    # Le blitting ne redessine que les objets mobiles.
    artistes = [roue, moyeu, rayon, tige, masse, verticale, fleche, info, sol]
    for curseur, point, _ in marqueurs:
        artistes.extend([curseur, point])
    amplitude = max(np.max(np.abs(a)), 1e-9)

    def actualiser(i):
        roue.center = (0, y_pivot)
        marques = np.arange(-0.30, 0.35, 0.05) - (x[i] % 0.05)
        sol.set_data(marques, np.zeros_like(marques))
        moyeu.center = roue.center
        # Roulement sans glissement (hypothèse visuelle).
        rotation = -(x[i] - x[0]) / r
        rayon.set_data([0, r * np.cos(rotation)],
                       [y_pivot, y_pivot + r * np.sin(rotation)])
        tige.set_data([0, x_cg[i]], [y_pivot, y_cg[i]])
        masse.set_data([x_cg[i]], [y_cg[i]])
        verticale.set_data([0, 0], [y_pivot, y_pivot + L])
        # Flèche à l'échelle de la commande sur l'ensemble de l'essai.
        fleche.set_position((0, y_pivot + 0.045))
        fleche.xy = (0.055 * a[i] / amplitude, y_pivot + 0.045)
        fleche.set_visible(abs(a[i]) > 1e-8)
        info.set_text(f"t = {t[i]:.3f} s\n"
                      f"Angle : {angle[i]:+.2f}°\n"
                      f"Commande : {commande[i]:+.2f} m/s²\n"
                      f"a réelle : {a[i]:+.2f} m/s²\n"
                      f"État : {'SATURÉ' if sature[i] else 'NORMAL'}\n"
                      f"x : {x[i]*100:+.1f} cm\n"
                      f"v : {v[i]:+.2f} m/s")
        for curseur, point, y in marqueurs:
            curseur.set_xdata([t[i], t[i]])
            point.set_data([t[i]], [y[i]])
        return artistes

    actualiser(0)
    animation = None
    if animer:
        # Repli automatique si le backend graphique ne supporte pas le blitting.
        animation = FuncAnimation(
            fig, actualiser, frames=indices, init_func=lambda: actualiser(0),
            interval=1000.0 / fps, repeat=True, repeat_delay=800,
            blit=fig.canvas.supports_blit, cache_frame_data=False
        )
        pause = False

        def clavier(event):
            nonlocal pause
            if event.key == " ":
                if pause:
                    animation.resume()
                else:
                    animation.pause()
                pause = not pause

        fig.canvas.mpl_connect("key_press_event", clavier)
    else:
        actualiser(len(t) - 1)

    return fig, animation, actualiser


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kp", type=float, default=KP)
    parser.add_argument("--kd", type=float, default=None,
                        help="Gain dérivé (critique par défaut si Kp > g)")
    parser.add_argument("--ki", type=float, default=15.0)
    parser.add_argument("--biais", type=float, default=0.0, help="Perte d’accélération en m/s²")
    parser.add_argument("--debut", type=float, default=1.0, help="Instant du biais en secondes")
    parser.add_argument("--amax", type=float, default=1.5, help="Accélération maximale absolue")
    parser.add_argument("--angle", type=float, default=THETA_INIT, help="Angle initial en degrés")
    parser.add_argument("--anti-windup", action="store_true", help="Active le clamping de l’intégrale")
    parser.add_argument("--sans-animation", action="store_true")
    parser.add_argument("--fps", type=int, default=60, help="Cadence graphique cible (15 à 120)")
    args = parser.parse_args()
    if not np.isfinite(args.kp) or args.kp < 0:
        parser.error("Kp doit être un nombre fini et positif ou nul.")

    if not 15 <= args.fps <= 120:
        parser.error("--fps doit être compris entre 15 et 120.")

    kd_crit = 2 * np.sqrt(L * (args.kp - G)) if args.kp > G else None
    if args.kd is None and kd_crit is None:
        parser.error("Kp <= g : spécifier --kd pour tester ce régime instable.")
    kd = kd_crit if args.kd is None else args.kd
    if not np.isfinite(kd) or kd < 0:
        parser.error("Kd doit être un nombre fini et positif ou nul.")
    if not all(np.isfinite(val) for val in (args.ki, args.biais, args.debut)) or args.ki < 0 or args.debut < 0:
        parser.error("Ki et début doivent être positifs ou nuls ; tous les paramètres doivent être finis.")
    if not np.isfinite(args.amax) or args.amax <= 0 or not np.isfinite(args.angle) or abs(args.angle) >= 90:
        parser.error("amax doit être strictement positif et angle compris entre -90 et 90 degrés.")
    data = simuler(args.kp, kd, args.ki, args.biais, args.debut, args.amax, args.angle, args.anti_windup)
    t, theta, omega, commande, x, v, integrale, a, perturbation = data
    print(f"Anti-windup     : {args.anti_windup}")
    print(f"Accélération max : {args.amax:.2f} m/s²")
    print(f"Durée saturée   : {np.count_nonzero(np.abs(commande[:-1] + perturbation[:-1]) > args.amax)*DT:.3f} s")
    print(f"Max |I|         : {np.max(np.abs(args.ki*integrale)):.3f} m/s²")
    print(f"Angle minimum   : {np.degrees(theta.min()):.3f} deg")
    hors_bande = np.flatnonzero(np.abs(np.degrees(theta)) > 0.2)
    if len(hors_bande) and hors_bande[-1] < len(t)-1:
        print(f"Temps de réponse (±0.2° jusqu’à fin) : {t[hors_bande[-1]+1]:.3f} s")
    print(f"Kp              : {args.kp:g} m/s²/rad")
    print(f"Kd              : {kd:.4f} m/s/rad")
    if kd_crit is not None:
        print(f"Amortissement   : {kd/kd_crit:.3f}")
    print(f"Ki              : {args.ki:g} m/s³/rad")
    print(f"Biais           : {-args.biais:+.3f} m/s² à t = {args.debut:g} s")
    print(f"I final         : {args.ki*integrale[-1]:+.4f} m/s²")
    print(f"Commande finale : {commande[-1]:+.4f} m/s²")
    print(f"a réelle finale : {a[-1]:+.4f} m/s²")
    print(f"Longueur        : {L*100:.1f} cm")
    print(f"Angle initial   : {np.degrees(theta[0]):.2f} deg")
    print(f"Angle final     : {np.degrees(theta[-1]):.2f} deg")
    print(f"Vitesse finale  : {omega[-1]:.3f} rad/s")
    print(f"Commande max    : {np.max(np.abs(commande)):.3f} m/s²")
    print(f"Vitesse base finale : {v[-1]:.3f} m/s")
    print(f"Déplacement max : {np.max(np.abs(x))*100:.2f} cm")
    if abs(theta[-1]) >= np.pi / 2:
        print(f"Temps de chute  : {t[-1]:.3f} s")
    else:
        print(f"Pas de chute sur {t[-1]:.3f} s (ne prouve pas la stabilité).")

    # Conserver la référence à animation jusqu'à la fermeture.
    fig, animation, _ = visualiser(data, args.kp, kd, args.ki, args.debut, args.amax, args.anti_windup, not args.sans_animation, args.fps)
    plt.show()


if __name__ == "__main__":
    main()