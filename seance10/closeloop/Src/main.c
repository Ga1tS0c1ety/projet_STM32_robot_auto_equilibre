/*
 * STM32F446RE - Seance 10.7
 * Comparaison FF, PI, FF+PI, FF+PID - M1, marche avant.
 * Protocole unique a vide / sous charge, 30 tr/min, 2 s maximum nominal.
 */
#include <stdint.h>
#include "uart.h"
#include "pwm.h"
#include "encoder.h"
#include "timebase.h"
#include "moteur.h"

#define REG32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define RCC_AHB1ENR REG32(0x40023830UL)
#define GPIOA_PUPDR REG32(0x4002000CUL)
#define GPIOC_MODER REG32(0x40020800UL)
#define GPIOC_IDR   REG32(0x40020810UL)

#define CPR              3881U
#define PERIODE_US       20000U
#define NB_MESURES       100U
#define CONSIGNE_MRPM    30000
#define DISTANCE_MAX_TICKS 4000U
#define DUREE_MAX_US     2100000U

/* Configuration de l'essai : changer uniquement ces deux valeurs.
   CHARGE_ML est une etiquette de journal, pas une mesure ni une protection. */
#ifndef STRATEGIE
#define STRATEGIE        0
#endif
#ifndef CHARGE_ML
#define CHARGE_ML        0U
#endif
#if STRATEGIE < 0 || STRATEGIE > 3
#error STRATEGIE doit valoir 0 (FF), 1 (PI), 2 (FF_PI), 3 (FF_PID)
#endif
#define PWM_MAX          60U
#define ARMEMENT_US      1000000U
#define REBOND_US        50000U
#define DEPART_US       3000000U
#define ABSENCE_US       400000U
#define DELAI_MAX_US     30000U
#define VITESSE_MAX_MRPM 100000

typedef struct {
    uint32_t t_us;
    uint32_t dt_us;
    int32_t delta;
    int32_t rpm_milli;
    int32_t erreur_milli;
    uint8_t pwm_applique;
    uint8_t pwm_calcule;
    int32_t p_milli;
    int32_t i_milli;
    int32_t d_milli;
} mesure_t;

static mesure_t mesures[NB_MESURES];
static uint32_t b1_repos;
static int32_t integrale_milli = 0;
static int32_t feedforward_milli;
static int32_t vitesse_precedente_milli = 0;
static int32_t derivee_filtree_milli = 0;

static const char *nom_strategie(void)
{
    switch (STRATEGIE) {
    case 0: return "FF";
    case 1: return "PI";
    case 2: return "FF_PI";
    default: return "FF_PID";
    }
}

static uint32_t b1_niveau(void)
{
    return (GPIOC_IDR >> 13U) & 1U;
}

static uint32_t b1_appuye(void)
{
    return b1_niveau() != b1_repos;
}

static void securite_arret(void)
{
    pwm_set_duty(0U);
    moteur_desactiver();
    moteur_arreter();
}

static void afficher_entier_signe(int32_t v)
{
    uint32_t m = (uint32_t)v;
    if (v < 0) {
        uart_send_char('-');
        m = 0U - m;
    }
    uart_send_uint(m);
}

static void afficher_rpm(int32_t v)
{
    uint32_t m = (uint32_t)v;
    if (v < 0) {
        uart_send_char('-');
        m = 0U - m;
    }
    uart_send_uint(m / 1000U);
    uart_send_char('.');
    uart_send_char((char)('0' + (m / 100U) % 10U));
    uart_send_char((char)('0' + (m / 10U) % 10U));
    uart_send_char((char)('0' + m % 10U));
}

static int32_t rpm_milli(int32_t delta, uint32_t dt_us)
{
    return (int32_t)(((int64_t)delta * 60000000000LL)
                   / ((int64_t)CPR * dt_us));
}

/* Modele statique inverse a vide, N = 0.987 * PWM - 1.119.
   Calcul en milli-points de PWM, sans arrondir prematurement. */
static int32_t calcul_feedforward_milli(int32_t ref_milli)
{
    if (ref_milli <= 0) {
        return 0;
    }
    int64_t duty = (((int64_t)ref_milli + 1119) * 1000 + 493) / 987;
    if (duty > (int32_t)PWM_MAX * 1000) {
        return (int32_t)PWM_MAX * 1000;
    }
    return (int32_t)duty;
}

/* Feedforward + PID discret, calcul en milli-points de PWM.
   P = 1.5 * e ; I += 8 * e * dt ; D = -0.02 * dN/dt filtre.
   e en milli-tr/min ; dt en microsecondes.
   L'integrale est signee, limitee a [-60,60] points.
   La commande totale reste dans [0,60] (marche avant seule).
   Anti-windup : ne pas integrer dans le sens d'une saturation. */
static uint8_t correcteur_pid(int32_t erreur_milli, int32_t vitesse_milli,
                              uint32_t dt_us, int32_t *p_milli)
{
    const int32_t limite = (int32_t)PWM_MAX * 1000;
    if (STRATEGIE == 0) {
        *p_milli = 0;
        integrale_milli = 0;
        derivee_filtree_milli = 0;
        return (uint8_t)((feedforward_milli + 500) / 1000);
    }
    *p_milli = (int32_t)(((int64_t)3 * erreur_milli) / 2);
    /* Derivee sur la mesure (evite le kick lie aux changements de consigne).
       Filtre passe-bas par Euler implicite, tau_D = 40000 us. */
    if (STRATEGIE == 3 && dt_us != 0U) {
        int32_t delta_vitesse = vitesse_milli - vitesse_precedente_milli;
        int32_t d_brut = (int32_t)(-20000LL * delta_vitesse / dt_us);
        derivee_filtree_milli += (int32_t)(
            ((int64_t)d_brut - derivee_filtree_milli) * dt_us /
            (40000LL + dt_us));
    }
    vitesse_precedente_milli = vitesse_milli;

    int32_t increment = (int32_t)(((int64_t)8 * erreur_milli * dt_us)
                                  / 1000000LL);

    int32_t candidat = integrale_milli + increment;
    int32_t i_min = (STRATEGIE == 1) ? 0 : -limite;
    if (candidat < i_min) {
        candidat = i_min;
    } else if (candidat > limite) {
        candidat = limite;
    }

    int32_t commande_candidate = feedforward_milli + *p_milli + candidat + derivee_filtree_milli;

    if (!((commande_candidate > limite && erreur_milli > 0) ||
          (commande_candidate < 0 && erreur_milli < 0))) {
        integrale_milli = candidat;
    }

    int32_t commande = feedforward_milli + *p_milli + integrale_milli + derivee_filtree_milli;
    if (commande < 0) {
        commande = 0;
    } else if (commande > limite) {
        commande = limite;
    }
    return (uint8_t)((commande + 500) / 1000);
}

static void attendre_armement(void)
{
    /* B1 doit etre relache lors du reset. */
    for (;;) {
        while (!b1_appuye()) {}
        uint32_t t = timebase_get_us();
        while (b1_appuye()) {
            if ((uint32_t)(timebase_get_us() - t) >= ARMEMENT_US) {
                /* Valider une liberation stable avant de continuer. */
                do {
                    while (b1_appuye()) {}
                    t = timebase_get_us();
                    while (!b1_appuye() &&
                           (uint32_t)(timebase_get_us() - t) < REBOND_US) {}
                } while (b1_appuye());
                return;
            }
        }
    }
}

int main(void)
{
    uart_init();
    timebase_init();
    pwm_init();
    moteur_init();
    securite_arret();
    encoder_init();

    /* Reprendre le PUPDR=5 valide a la seance 9 :
       PA0 et PA1 en pull-up, sans modifier les autres broches. */
    GPIOA_PUPDR = (GPIOA_PUPDR & ~0xFUL) | 0x5UL;

    /* B1 sur PC13 : utiliser le niveau de repos de la carte. */
    RCC_AHB1ENR |= (1UL << 2U);
    (void)RCC_AHB1ENR;
    GPIOC_MODER &= ~(3UL << 26U);
    b1_repos = b1_niveau();

    uart_send_string("\r\nS10.7,M1,MODE=");
    uart_send_string(nom_strategie());
    uart_send_string(",CHARGE_ML=");
    uart_send_uint(CHARGE_ML);
    uart_send_string(",REF_RPM=30,PWM_MAX=60,Ts_us=20000,CPR=3881,MAX_TICKS=4000,NB=100\r\n");
    uart_send_string("B1_REPOS=");
    uart_send_uint(b1_repos);
    uart_send_string("\r\nPRET : maintenir B1 1 s puis relacher. B1 en marche = STOP.\r\n");
    attendre_armement();

    uart_send_string("DEPART_DANS_3S\r\n");
    uint32_t attente = timebase_get_us();
    while ((uint32_t)(timebase_get_us() - attente) < DEPART_US) {
        if (b1_appuye()) {
            securite_arret();
            uart_send_string("FIN,ANNULE,PWM=0,STBY=0\r\n");
            for (;;) {}
        }
    }

    moteur_avant();
    uint32_t precedent = timebase_get_us();
    uint32_t debut = precedent;
    uint32_t derniere_transition = precedent;
    uint32_t ancien_compteur = (uint32_t)encoder_get_count();
    uint32_t origine_compteur = ancien_compteur;
    uint32_t parcours_ticks = 0U;
    uint32_t n = 0U;
    const char *raison = "OK";

    feedforward_milli = (STRATEGIE == 1) ? 0 : calcul_feedforward_milli(CONSIGNE_MRPM);
    int32_t p_milli = 0;
    uint8_t pwm_actuel = correcteur_pid(CONSIGNE_MRPM, 0, 0U, &p_milli);
    pwm_set_duty(pwm_actuel);
    moteur_activer();

    while (n < NB_MESURES) {
        if (b1_appuye()) {
            raison = "STOP_B1";
            break;
        }

        uint32_t maintenant = timebase_get_us();
        /* Controle de position entre les acquisitions, en plus de la
           limite de parcours cumule a chaque echantillon. */
        int32_t position = (int32_t)((uint32_t)encoder_get_count() - origine_compteur);
        if (position >= (int32_t)DISTANCE_MAX_TICKS ||
            position <= -(int32_t)DISTANCE_MAX_TICKS) {
            raison = "DISTANCE_MAX";
            break;
        }
        if ((uint32_t)(maintenant - debut) >= DUREE_MAX_US) {
            raison = "DUREE_MAX";
            break;
        }
        uint32_t dt = maintenant - precedent;
        if (dt < PERIODE_US) {
            continue;
        }
        if (dt > DELAI_MAX_US) {
            raison = "RETARD_BOUCLE";
            break;
        }

        uint32_t compteur = (uint32_t)encoder_get_count();
        /* Soustraction modulaire : TIM2 peut deborder sur 32 bits.
           Conversion signee valable avec la toolchain GCC ARM. */
        int32_t delta = (int32_t)(compteur - ancien_compteur);

        /* Ecarter une variation manifestement aberrante avant le calcul. */
        if (delta > 1000 || delta < -1000) {
            raison = "DELTA_ANORMAL";
            break;
        }

        parcours_ticks += (uint32_t)(delta < 0 ? -delta : delta);

        /* Avec le cablage actuel, moteur_avant donne delta negatif. */
        int32_t vitesse = -rpm_milli(delta, dt);
        int32_t erreur = CONSIGNE_MRPM - vitesse;
        uint8_t pwm_suivant = correcteur_pid(erreur, vitesse, dt, &p_milli);

        mesures[n].t_us = maintenant - debut;
        mesures[n].dt_us = dt;
        mesures[n].delta = delta;
        mesures[n].rpm_milli = vitesse;
        mesures[n].erreur_milli = erreur;
        mesures[n].pwm_applique = pwm_actuel;
        mesures[n].pwm_calcule = pwm_suivant;
        mesures[n].p_milli = p_milli;
        mesures[n].i_milli = integrale_milli;
        mesures[n].d_milli = derivee_filtree_milli;
        n++;

        ancien_compteur = compteur;
        precedent = maintenant;

        if (delta != 0) {
            derniere_transition = maintenant;
        }
        if ((uint32_t)(maintenant - derniere_transition) >= ABSENCE_US) {
            raison = "ABSENCE_COMPTAGE";
            break;
        }
        if (vitesse > VITESSE_MAX_MRPM || vitesse < -VITESSE_MAX_MRPM) {
            raison = "VITESSE_ANORMALE";
            break;
        }
        if (delta > 2) {
            raison = "SENS_INVERSE";
            break;
        }

        /* La vitesse mesurée correspond au PWM de la fenetre precedente.
           La nouvelle commande sera active pendant la fenetre suivante. */
        if (parcours_ticks >= DISTANCE_MAX_TICKS) {
            raison = "DISTANCE_MAX";
            break;
        }
        if (n < NB_MESURES) {
            pwm_set_duty(pwm_suivant);
            pwm_actuel = pwm_suivant;
        }
    }

    /* Toute transmission UART a lieu apres l'arret du moteur. */
    securite_arret();

    uart_send_string("n,t_us,dt_us,delta_ticks,rpm_avant,erreur_rpm,pwm_applique,pwm_calcule,FF_pct,P_pct,I_pct,D_pct\r\n");
    for (uint32_t i = 0; i < n; i++) {
        uart_send_uint(i + 1U); uart_send_char(',');
        uart_send_uint(mesures[i].t_us); uart_send_char(',');
        uart_send_uint(mesures[i].dt_us); uart_send_char(',');
        afficher_entier_signe(mesures[i].delta); uart_send_char(',');
        afficher_rpm(mesures[i].rpm_milli); uart_send_char(',');
        afficher_rpm(mesures[i].erreur_milli); uart_send_char(',');
        uart_send_uint(mesures[i].pwm_applique); uart_send_char(',');
        uart_send_uint(mesures[i].pwm_calcule); uart_send_char(',');
        afficher_rpm(feedforward_milli); uart_send_char(',');
        afficher_rpm(mesures[i].p_milli); uart_send_char(',');
        afficher_rpm(mesures[i].i_milli); uart_send_char(',');
        afficher_rpm(mesures[i].d_milli); uart_send_string("\r\n");
    }
    uart_send_string("FIN,");
    uart_send_string(raison);
    uart_send_string(",PWM=0,STBY=0,PARCOURS_ECHANT_TICKS=");
    uart_send_uint(parcours_ticks);
    uart_send_string("\r\n");
    for (;;) {}
}