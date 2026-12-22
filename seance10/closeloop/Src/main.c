/*
 * STM32F446RE - Seance 10.2
 * Asservissement P a 50 Hz, moteur M1 a vide, marche avant.
 * Kp = 1.5 point de PWM / tr/min. Un seul essai par reset.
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
#define NB_MESURES       150U
#define CONSIGNE_MRPM    40000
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
} mesure_t;

static mesure_t mesures[NB_MESURES];
static uint32_t b1_repos;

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

/* P seul : Kp = 3/2, pas de terme anticipatif.
   Entree en milli-tr/min ; sortie en points de PWM entiers.
   Arrondi au point le plus proche puis saturation [0,60]. */
static uint8_t correcteur_p(int32_t erreur_milli)
{
    if (erreur_milli <= 0) {
        return 0U;
    }
    int64_t duty = ((int64_t)3 * erreur_milli + 500) / 1000;
    if (duty > PWM_MAX) {
        return PWM_MAX;
    }
    return (uint8_t)duty;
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

    uart_send_string("\r\nS10.2,M1,P,Kp=3.0,REF_RPM=40,PWM_MAX=60,Ts_us=20000,CPR=3881\r\n");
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
    uint32_t n = 0U;
    const char *raison = "OK";

    uint8_t pwm_actuel = correcteur_p(CONSIGNE_MRPM);
    pwm_set_duty(pwm_actuel);
    moteur_activer();

    while (n < NB_MESURES) {
        if (b1_appuye()) {
            raison = "STOP_B1";
            break;
        }

        uint32_t maintenant = timebase_get_us();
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

        /* Avec le cablage actuel, moteur_avant donne delta negatif. */
        int32_t vitesse = -rpm_milli(delta, dt);
        int32_t erreur = CONSIGNE_MRPM - vitesse;
        uint8_t pwm_suivant = correcteur_p(erreur);

        mesures[n].t_us = maintenant - debut;
        mesures[n].dt_us = dt;
        mesures[n].delta = delta;
        mesures[n].rpm_milli = vitesse;
        mesures[n].erreur_milli = erreur;
        mesures[n].pwm_applique = pwm_actuel;
        mesures[n].pwm_calcule = pwm_suivant;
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
        if (n < NB_MESURES) {
            pwm_set_duty(pwm_suivant);
            pwm_actuel = pwm_suivant;
        }
    }

    /* Toute transmission UART a lieu apres l'arret du moteur. */
    securite_arret();

    uart_send_string("n,t_us,dt_us,delta_ticks,rpm_avant,erreur_rpm,pwm_applique,pwm_calcule\r\n");
    for (uint32_t i = 0; i < n; i++) {
        uart_send_uint(i + 1U); uart_send_char(',');
        uart_send_uint(mesures[i].t_us); uart_send_char(',');
        uart_send_uint(mesures[i].dt_us); uart_send_char(',');
        afficher_entier_signe(mesures[i].delta); uart_send_char(',');
        afficher_rpm(mesures[i].rpm_milli); uart_send_char(',');
        afficher_rpm(mesures[i].erreur_milli); uart_send_char(',');
        uart_send_uint(mesures[i].pwm_applique); uart_send_char(',');
        uart_send_uint(mesures[i].pwm_calcule); uart_send_string("\r\n");
    }
    uart_send_string("FIN,");
    uart_send_string(raison);
    uart_send_string(",PWM=0,STBY=0\r\n");
    for (;;) {}
}