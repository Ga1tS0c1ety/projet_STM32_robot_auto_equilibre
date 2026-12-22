#ifndef REGULATION_H
#define REGULATION_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Regulation de vitesse FF + PI.
 *
 * Grandeurs entieres :
 *   vitesses et erreur : milli-tr/min (30000 = 30 tr/min).
 *   temps              : microsecondes.
 *   FF, P, I           : milli-points de PWM (31529 = 31,529 %).
 *
 * La commande retournee est un rapport cyclique entier, de 0 a pwm_max.
 * Le module ne lit ni l'encodeur ni le timer et ne commande pas le moteur.
 * Marche avant uniquement : le signe de l'encodeur doit etre normalise
 * par l'appelant. La direction et l'arret materiel restent dans main.c.
 */

typedef struct {
    int32_t kp_milli;          /* 1500 = 1,5 point PWM / tr/min */
    int32_t ki_milli;          /* 8000 = 8 points PWM / (tr/min.s) */
    int32_t pente_milli;       /* 987 = 0,987 tr/min / point PWM */
    int32_t offset_mrpm;       /* -1119 = -1,119 tr/min */
    uint8_t pwm_max;           /* Limite du rapport cyclique, en % */
} regulation_config_t;

typedef struct {
    regulation_config_t config;
    int32_t integrale_milli;
    bool initialisee;
} regulation_t;

typedef struct {
    bool valide;
    uint8_t pwm_pct;
    int32_t erreur_mrpm;
    int32_t ff_milli;
    int32_t p_milli;
    int32_t i_milli;
} regulation_resultat_t;

/* Configuration M1 validee a la seance 10. */
extern const regulation_config_t REGULATION_CONFIG_M1;

/* Initialiser une instance independante par moteur. */
bool regulation_init(regulation_t *reg, const regulation_config_t *config);

/* Effacer la memoire I sans modifier les parametres. */
void regulation_reset(regulation_t *reg);

/*
 * Calculer une commande FF + PI (periode nominale 20000 us).
 *
 * dt_us == 0 : calcul initial sans integration.
 * dt_us > 30000 : resultat invalide, PWM nul et integrale remise a zero.
 * Consigne nulle : arret demande, PWM nul et integrale remise a zero.
 * Consigne negative ou vitesses hors [-100000, 100000] mrpm :
 * resultat invalide, PWM nul et integrale remise a zero.
 *
 * Si resultat.valide == false, l'appelant doit arreter/desactiver
 * le moteur. Le module ne remplace pas les protections de S10.
 */
regulation_resultat_t regulation_calculer(regulation_t *reg,
                                          int32_t consigne_mrpm,
                                          int32_t vitesse_mrpm,
                                          uint32_t dt_us);

#endif