#!/usr/bin/env python3
"""Séance 11 — Commande en cascade vitesse (P) et angle (PD).

Exemples :
    python commande_cascade.py --sans-vitesse
    python commande_cascade.py
    python commande_cascade.py --v0 0 --vref 0.3 --arret 4
"""
import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle

G = 9.81
L = 0.15
DT = 0.001
DUREE = 8.0
KP = 15.0
KD = 2*np.sqrt(L*(KP-G))
KV = 0.05

def simuler(kv, v0, vref, amax, angle_max, arret=None, angle_init=0):
    # Modèle idéal à accélération commandée, sans biais ni frottement.
    # Les boucles sont évaluées à 1 ms ; Kv faible rend la boucle externe lente.
    theta, omega, x, v = np.radians(angle_init), 0.0, 0.0, v0
    historique = []
    for k in range(round(DUREE/DT)+1):
        t = k*DT
        consigne_v = 0.0 if arret is not None and t >= arret else vref

        # Boucle externe de vitesse : P, en rad/(m/s).
        theta_ref = np.clip(kv*(consigne_v-v),
                            -np.radians(angle_max), np.radians(angle_max))

        # Boucle interne d’angle : PD avec dérivée sur la mesure.
        demande = KP*(theta-theta_ref) + KD*omega
        a = np.clip(demande, -amax, amax)
        historique.append((t, theta, omega, demande, x, v,
                           theta_ref, consigne_v, a))
        if abs(theta) >= np.pi/2 or k == round(DUREE/DT):
            break

        alpha = (G*np.sin(theta)-a*np.cos(theta))/L
        omega += alpha*DT
        theta += omega*DT
        v += a*DT
        x += v*DT
    return np.array(historique).T

def visualiser(data, kv, amax, animer=True, fps=60):
    t, theta, omega, commande, x, v, theta_ref, v_ref, a = data
    angle = np.degrees(theta)
    sature = np.abs(commande) > amax

    fig = plt.figure(figsize=(13, 8), layout="constrained")
    mode = "PD angle seul" if kv == 0 else "Cascade P vitesse / PD angle"
    fig.suptitle(f"STM32 — Séance 11 | {mode} | Kv = {kv:g}",
                 fontsize=16, fontweight="bold")
    gs = fig.add_gridspec(4, 2, width_ratios=[1.05, 1.2])
    ax_robot = fig.add_subplot(gs[:, 0])
    axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]
    courbes = [
        (angle, "Angle (°)", "#2563eb"),
        (omega, "Vitesse ang. (rad/s)", "#ea580c"),
        (commande, "Accélération (m/s²)", "#059669"),
        (v, "Vitesse base (m/s)", "#9333ea"),
    ]
    marqueurs = []
    for ax, (y, label, couleur) in zip(axes, courbes):
        ax.plot(t, y, color=couleur, lw=2, label="Mesure" if ax is not axes[2] else "Demandée")
        ax.axhline(0, color="gray", lw=0.8, ls="--")
        ax.set_ylabel(label)
        ax.set_xlim(0, max(t[-1], DT))
        ax.grid(alpha=0.2)
        ax.fill_between(t, 0, 1, where=sature,
                        transform=ax.get_xaxis_transform(),
                        color="#f59e0b", alpha=0.16, linewidth=0)
        curseur = ax.axvline(0, color="#475569", lw=1, ls=":")
        point, = ax.plot([t[0]], [y[0]], "o", color=couleur, ms=6)
        marqueurs.append((curseur, point, y))
    axes[0].plot(t, np.degrees(theta_ref), "--", color="#64748b", label="Consigne angle")
    axes[0].legend(loc="best", fontsize=9)
    axes[2].plot(t, a, ":", color="#0f172a", lw=1.5, label="Réelle")
    axes[2].axhline(amax, color="#dc2626", ls="--", lw=1, label="Limites")
    axes[2].axhline(-amax, color="#dc2626", ls="--", lw=1)
    axes[2].legend(loc="best", ncol=3, fontsize=9)
    axes[3].plot(t, v_ref, "--", color="#64748b", label="Consigne vitesse")
    axes[3].legend(loc="best", fontsize=9)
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
                      f"Angle cible : {np.degrees(theta_ref[i]):+.2f}°\n"
                      f"Commande : {commande[i]:+.2f} m/s²\n"
                      f"a réelle : {a[i]:+.2f} m/s²\n"
                      f"État : {'SATURÉ' if sature[i] else 'NORMAL'}\n"
                      f"x : {x[i]*100:+.1f} cm\n"
                      f"v : {v[i]:+.2f} m/s / cible {v_ref[i]:+.2f}")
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
    parser.add_argument("--kv", type=float, default=KV)
    parser.add_argument("--v0", type=float, default=.48)
    parser.add_argument("--vref", type=float, default=0.0)
    parser.add_argument("--arret", type=float, default=None, help="Instant où la consigne passe à zéro")
    parser.add_argument("--angle-init", type=float, default=0.0)
    parser.add_argument("--angle-max", type=float, default=6.0)
    parser.add_argument("--amax", type=float, default=1.5)
    parser.add_argument("--sans-vitesse", action="store_true")
    parser.add_argument("--sans-animation", action="store_true")
    parser.add_argument("--fps", type=int, default=60)
    args = parser.parse_args()
    if not all(np.isfinite(val) for val in (args.kv, args.v0, args.vref, args.angle_init, args.angle_max, args.amax)):
        parser.error("Les paramètres doivent être finis.")
    if not (args.kv >= 0 and args.amax > 0 and 0 < args.angle_max < 90 and abs(args.angle_init)<90 and 15 <= args.fps <= 120):
        parser.error("Paramètres hors limites.")
    if args.arret is not None and (not np.isfinite(args.arret) or not 0 <= args.arret <= DUREE):
        parser.error("--arret doit être compris entre 0 et 8 s.")
    kv = 0.0 if args.sans_vitesse else args.kv
    data = simuler(kv, args.v0, args.vref, args.amax, args.angle_max, args.arret, args.angle_init)
    t, theta, omega, commande, x, v, theta_ref, v_ref, a = data
    print(f"Kv                : {kv:.3f} rad/(m/s)")
    print(f"Kp                : {KP:.2f}")
    print(f"Kd                : {KD:.4f}")
    print(f"Vitesse initiale  : {v[0]:+.3f} m/s")
    print(f"Vitesse finale    : {v[-1]:+.6f} m/s")
    print(f"Consigne finale   : {v_ref[-1]:+.3f} m/s")
    print(f"Angle final       : {np.degrees(theta[-1]):+.5f} deg")
    print(f"Angle max absolu  : {np.max(np.abs(np.degrees(theta))):.3f} deg")
    print(f"Position finale   : {x[-1]:+.3f} m")
    print(f"Durée saturée     : {np.count_nonzero(np.abs(commande[:-1])>args.amax)*DT:.3f} s")
    if abs(theta[-1]) >= np.pi/2:
        print(f"Chute à t={t[-1]:.3f} s")
    fig, animation, _ = visualiser(data, kv, args.amax, not args.sans_animation, args.fps)
    plt.show()

if __name__ == "__main__":
    main()