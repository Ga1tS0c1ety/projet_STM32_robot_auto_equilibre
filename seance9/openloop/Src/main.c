/*
 * SEANCE 9 - CARACTERISATION EN CHARGE
 * NUCLEO-F446RE - Bare-metal
 *
 * Moteur M1 - PWM 40 %
 *
 * Essai 1 : bouteille + 100 ml
 * Essai 2 : bouteille + 75 ml
 * Essai 3 : bouteille + 50 ml
 *
 * Un seul essai par RESET.
 *
 * Stabilisation : 600 ms
 * Mesure        : 800 ms
 * Duree totale  : 1400 ms
 *
 * Encodeur :
 * PA0 / PA1 avec pull-up internes
 * Resolution : 3881 ticks/tour
 *
 * B1 : demarrage et interruption
 *
 * Verifier fixation, course libre et limites electriques.
 */

#include <stdint.h>

#include "uart.h"
#include "timebase.h"
#include "pwm.h"
#include "encoder.h"
#include "moteur.h"

/* ============================================================
 * CONFIGURATION
 * ============================================================ */

#define PROFIL_MAX 40

#define CPR        3881U
#define COURSE_MAX 4000U

#define STEP       100000U

#define WARM       6U
#define MEAS       8U

#define LEN        (WARM + MEAS)

#define BIT(n)     (1U << (n))

#ifndef REG
#define REG(a) (*(volatile uint32_t *)(a))
#endif

/* ============================================================
 * REGISTRES RCC
 * ============================================================ */

#define RCC_AHB1ENR REG(0x40023830UL)
#define RCC_CFGR    REG(0x40023808UL)

/* ============================================================
 * REGISTRES GPIOA
 * ============================================================ */

#define A_MODE      REG(0x40020000UL)
#define A_PULL      REG(0x4002000CUL)
#define A_IDR       REG(0x40020010UL)
#define A_BSRR      REG(0x40020018UL)

/* ============================================================
 * REGISTRES GPIOC
 * ============================================================ */

#define C_MODE      REG(0x40020800UL)
#define C_PULL      REG(0x4002080CUL)
#define C_IDR       REG(0x40020810UL)
#define C_BSRR      REG(0x40020818UL)

/* ============================================================
 * TIM2 - ENCODEUR
 * ============================================================ */

#define T2_CR1      REG(0x40000000UL)
#define T2_SMCR     REG(0x40000008UL)
#define T2_CCMR1    REG(0x40000018UL)
#define T2_CCER     REG(0x40000020UL)
#define T2_ARR      REG(0x4000002CUL)

/* ============================================================
 * TIM3 - PWM
 * ============================================================ */

#define T3_PSC      REG(0x40000428UL)
#define T3_ARR      REG(0x4000042CUL)
#define T3_CCR1     REG(0x40000434UL)

/* ============================================================
 * TIM5 - BASE DE TEMPS
 * ============================================================ */

#define T5_PSC      REG(0x40000C28UL)

/* ============================================================
 * PLAN EXPERIMENTAL
 * ============================================================ */

typedef struct
{
    uint8_t pwm;
    uint8_t filtre;

} Essai;

static const Essai plan[] =
{
    {40, 0}
};

#define NB (sizeof(plan) / sizeof(plan[0]))

/* ============================================================
 * STRUCTURE DE MESURE
 * ============================================================ */

typedef struct
{
    uint32_t us;

    uint32_t a;
    uint32_t b;

    uint32_t sens1;
    uint32_t sens2;

    uint32_t sauts;

    uint32_t gap;

    uint32_t high;
    uint32_t cycles;

    int32_t cnt;

} Ligne;

/* Stockage des acquisitions en RAM */

static Ligne buf[LEN];

static unsigned n;

static uint32_t ccr;

/* ============================================================
 * FONCTIONS UART
 * ============================================================ */

static void txt(const char *s)
{
    uart_send_string(s);
}

static void num(uint32_t v)
{
    uart_send_uint(v);
}

static void champ(const char *s, uint32_t v)
{
    txt(s);
    num(v);
}

static uint32_t mag(int32_t x)
{
    return x < 0 ? 0U - (uint32_t)x : (uint32_t)x;
}

static void signe(int32_t v)
{
    if (v < 0)
    {
        uart_send_char('-');
    }

    num(mag(v));
}

static void col(uint32_t x)
{
    champ(",", x);
}

/* ============================================================
 * BOUTON BLEU B1
 * ============================================================ */

static int bouton(void)
{
    return (C_IDR & BIT(13)) == 0U;
}

/* ============================================================
 * LED LD2
 * ============================================================ */

static void led(unsigned on)
{
    A_BSRR = on ? BIT(5) : BIT(21);
}

/* ============================================================
 * ARRET MOTEUR
 * ============================================================ */

static void couper(void)
{
    moteur_desactiver();

    pwm_set_duty(0U);

    moteur_arreter();

    led(0);
}

/* ============================================================
 * FIN DU PROGRAMME
 * ============================================================ */

static void fin(const char *motif)
{
    couper();

    txt("\r\nFIN,");
    txt(motif);
    txt(",STBY=0,PWM=0\r\n");

    for (;;)
    {
    }
}

/* ============================================================
 * INITIALISATION
 * ============================================================ */

static void init(void)
{
    /* Activation horloges GPIOA et GPIOC */

    RCC_AHB1ENR |= BIT(0) | BIT(2);

    (void)RCC_AHB1ENR;

    /*
     * Prechargement PC0, PC1 et PC2 a zero.
     * Driver maintenu desactive.
     */

    C_BSRR = 7U << 16;

    /* Configuration des GPIO */

    C_MODE = (C_MODE & ~(0x3FU | (3U << 26)))
             | 0x15U;

    C_PULL = (C_PULL & ~(3U << 26))
             | BIT(26);

    /* Initialisation LED */

    led(0);

    A_MODE = (A_MODE & ~(3U << 10))
             | BIT(10);

    /* Initialisation PWM */

    pwm_init();

    couper();

    /* Initialisation des pilotes */

    uart_init();

    timebase_init();

    encoder_init();

    /* Activation pull-up PA0 et PA1 */

    A_PULL = (A_PULL & ~0xFU) | 0x5U;

    champ("\r\nPULL_PA0_PA1=", A_PULL & 0xFU);

    if ((A_PULL & 0xFU) != 5U)
    {
        fin("PULL_PA0_PA1");
    }

    /* Affichage configuration */

    champ("\r\nS9,M1,profil=", PROFIL_MAX);

    champ(",nb=", NB);

    champ(",CPR=", CPR);

    champ(",RCC_CFGR=", RCC_CFGR);

    champ(",PSC5=", T5_PSC);

    champ(",PSC3=", T3_PSC);

    champ(",ARR3=", T3_ARR);

    champ(",CCMR1=", T2_CCMR1);

    champ(",CCER=", T2_CCER);

    txt("\r\n");

    /* Verification horloges et timers */

    if ((RCC_CFGR & 0x1CFCU) ||
        T5_PSC != 15U ||
        T3_PSC != 15U ||
        T3_ARR != 999U ||
        (T2_SMCR & 7U) != 3U ||
        T2_ARR != UINT32_MAX ||
        (T2_CR1 & 0x301U) != 1U ||
        (T2_CCMR1 & 0x0F0FU) != 0x0101U ||
        (T2_CCER & 0xAAU) != 0U)
    {
        fin("CONFIG_HORLOGE_OU_TIMER");
    }
}

/* ============================================================
 * GESTION DU BOUTON
 * ============================================================ */

static void stable(int attendu, uint32_t us)
{
    uint32_t t = timebase_get_us();

    for (;;)
    {
        uint32_t now = timebase_get_us();

        if (bouton() != attendu)
        {
            t = now;
        }

        if (now - t >= us)
        {
            return;
        }
    }
}

static void armer(void)
{
    txt("PRET : maintenir B1 bleu 1 s puis relacher. ");
    txt("B1 en marche = STOP.\r\n");

    stable(0, 100000U);

    stable(1, 800000U);

    stable(0, 100000U);
}

/* ============================================================
 * TEMPORISATION SURVEILLEE
 * ============================================================ */

static void pause_us(uint32_t us)
{
    uint32_t t = timebase_get_us();

    while (timebase_get_us() - t < us)
    {
        if (bouton())
        {
            fin("B1");
        }
    }
}

/* ============================================================
 * FILTRE NUMERIQUE
 * ============================================================ */

static void filtre(unsigned f)
{
    T2_CR1 &= ~1U;

    T2_CCMR1 = (T2_CCMR1 & ~0xF0F0U)
               | (f << 4)
               | (f << 12);

    T2_CR1 |= 1U;

    pause_us(10000U);

    if ((T2_CCMR1 & 0xF0F0U)
        != ((f << 4) | (f << 12)))
    {
        fin("FILTRE");
    }
}

/* ============================================================
 * ANALYSE DES TRANSITIONS ENCODEUR
 * ============================================================ */

static inline void edge(
    Ligne *q,
    unsigned old,
    unsigned cur)
{
    unsigned d = old ^ cur;

    if (d & 1U)
    {
        ++q->a;
    }

    if (d & 2U)
    {
        ++q->b;
    }

    if (d == 3U)
    {
        ++q->sauts;
    }
    else if (d != 0U)
    {
        if ((old ^ (cur >> 1)) & 1U)
        {
            ++q->sens1;
        }
        else
        {
            ++q->sens2;
        }
    }
}

/* ============================================================
 * EXECUTION DE L'ESSAI
 * ============================================================ */

static const char *tourner(Essai e)
{
    n = 0U;

    ccr = 0U;

    /* Reinitialisation buffer */

    for (unsigned j = 0; j < LEN; ++j)
    {
        buf[j] = (Ligne){0};
    }

    /* Configuration moteur */

    moteur_avant();

    pwm_set_duty(e.pwm);

    pause_us(3000U);

    ccr = T3_CCR1;

    if (ccr != 10U * e.pwm)
    {
        return "CCR3";
    }

    /* Position initiale */

    uint32_t prev = (uint32_t)encoder_get_count();

    uint32_t depart = prev;

    /* Etat initial des GPIO */

    uint32_t pin = A_IDR;

    uint32_t t = timebase_get_us();

    uint32_t last = t;

    uint32_t limite = t;

    unsigned pauvre = 0;

    /* Activation moteur */

    moteur_activer();

    /* 14 acquisitions de 100 ms */

    for (unsigned j = 0; j < LEN; ++j)
    {
        Ligne *q = &buf[j];

        uint32_t now;
        uint32_t p;

        do
        {
            /* Surveillance bouton */

            if (bouton())
            {
                couper();

                return "B1";
            }

            /* Acquisition GPIO et temps */

            p = A_IDR;

            now = timebase_get_us();

            uint32_t gap = now - last;

            if (gap > q->gap)
            {
                q->gap = gap;
            }

            /* Protection temporelle */

            if (gap > 5000U ||
                now - t > 1500000U)
            {
                couper();

                return "TEMPS";
            }

            /* Mesure PWM */

            if (pin & BIT(6))
            {
                q->high += gap;
            }

            if ((p & BIT(6)) &&
                !(pin & BIT(6)))
            {
                ++q->cycles;
            }

            /* Analyse encodeur */

            if ((p ^ pin) & 3U)
            {
                edge(q, pin & 3U, p & 3U);
            }

            last = now;

            pin = p;

        } while (now - limite < STEP);

        /* Lecture TIM2 */

        uint32_t cnt =
            (uint32_t)encoder_get_count();

        /* LED : debut de mesure permanente */

        if (j + 1U == WARM)
        {
            led(1);
        }

        /* Arret apres 1,4 seconde */

        if (j + 1U == LEN)
        {
            couper();
        }

        /* Enregistrement */

        q->us = now - limite;

        q->cnt = (int32_t)(cnt - prev);

        limite = now;

        prev = cnt;

        n = j + 1U;

        /* Protection contre une course excessive */

        if (mag((int32_t)(cnt - depart)) >= COURSE_MAX)
        {
            couper();

            return "COURSE_MAX";
        }

        /* Protection comptage faible */

        pauvre = (mag(q->cnt) < 4U)
                 ? pauvre + 1U
                 : 0U;

        if (pauvre >= 2U)
        {
            couper();

            return "COMPTAGE_FAIBLE";
        }
    }

    return "OK";
}

/* ============================================================
 * AFFICHAGE DES RESULTATS
 * ============================================================ */

static void rapport(
    unsigned id,
    Essai e,
    const char *etat)
{
    Ligne s = {0};

    int32_t mini = INT32_MAX;
    int32_t maxi = INT32_MIN;

    txt("id,n,led,dt_us,TIM2,edgesA,edgesB,");
    txt("sens1,sens2,sauts2bits,gap_max_us,");
    txt("PA6_high_us,PA6_rises\r\n");

    for (unsigned j = 0; j < n; ++j)
    {
        Ligne q = buf[j];

        num(id);

        col(j + 1U);

        col(j >= WARM);

        col(q.us);

        txt(",");

        signe(q.cnt);

        col(q.a);

        col(q.b);

        col(q.sens1);

        col(q.sens2);

        col(q.sauts);

        col(q.gap);

        col(q.high);

        col(q.cycles);

        txt("\r\n");

        /* Ignorer les 600 premieres ms */

        if (j < WARM)
        {
            continue;
        }

        /* Accumulation des mesures */

        s.us += q.us;

        s.cnt += q.cnt;

        s.a += q.a;

        s.b += q.b;

        s.sens1 += q.sens1;

        s.sens2 += q.sens2;

        s.sauts += q.sauts;

        s.high += q.high;

        s.cycles += q.cycles;

        if (q.gap > s.gap)
        {
            s.gap = q.gap;
        }

        if (q.cnt < mini)
        {
            mini = q.cnt;
        }

        if (q.cnt > maxi)
        {
            maxi = q.cnt;
        }
    }

    /* Resume */

    champ("RESULTAT,id=", id);

    champ(",pwm=", e.pwm);

    champ(",filtre=", e.filtre);

    champ(",ccr=", ccr);

    txt(",etat=");

    txt(etat);

    champ(",n=", n);

    champ(",dt_us=", s.us);

    if (n == LEN && s.us)
    {
        /* Calcul RPM avec deux decimales */

        uint64_t denom =
            (uint64_t)CPR * s.us;

        uint32_t r =
            (uint32_t)(
                ((uint64_t)mag(s.cnt)
                 * 6000000000ULL
                 + denom / 2U)
                / denom
            );

        txt(",delta=");

        signe(s.cnt);

        txt(",rpm=");

        if (s.cnt < 0)
        {
            txt("-");
        }

        num(r / 100U);

        txt(".");

        if (r % 100U < 10U)
        {
            txt("0");
        }

        num(r % 100U);

        txt(",min100=");

        signe(mini);

        txt(",max100=");

        signe(maxi);

        champ(",A=", s.a);

        champ(",B=", s.b);

        champ(",sens1=", s.sens1);

        champ(",sens2=", s.sens2);

        champ(",sauts=", s.sauts);

        champ(",gap_us=", s.gap);

        champ(
            ",PA6_permille=",
            (uint32_t)(
                ((uint64_t)s.high * 1000U
                 + s.us / 2U)
                / s.us
            )
        );

        champ(",PA6_rises=", s.cycles);
    }

    txt("\r\n");
}

/* ============================================================
 * PROGRAMME PRINCIPAL
 * ============================================================ */

int main(void)
{
    init();

    armer();

    for (unsigned i = 0; i < NB; ++i)
    {
        Essai e = plan[i];

        champ("ESSAI,id=", i + 1U);

        champ(",pwm=", e.pwm);

        champ(",filtre=", e.filtre);

        txt(",depart_dans_3s\r\n");

        /* Attente avant demarrage */

        pause_us(2500000U);

        filtre(e.filtre);

        /* Verification immobilite */

        uint32_t p =
            (uint32_t)encoder_get_count();

        pause_us(500000U);

        int32_t repos =
            (int32_t)(
                (uint32_t)encoder_get_count() - p
            );

        if (mag(repos) > 4U)
        {
            txt("repos=");

            signe(repos);

            fin("ROUE_OU_BRUIT_AU_REPOS");
        }

        /* Execution de l'essai */

        const char *etat = tourner(e);

        couper();

        rapport(i + 1U, e, etat);

        if (etat[0] != 'O')
        {
            fin(etat);
        }
    }

    filtre(0U);

    fin("OK");

    return 0;
}