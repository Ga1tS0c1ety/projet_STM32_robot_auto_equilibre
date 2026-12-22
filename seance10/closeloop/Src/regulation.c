#include "regulation.h"
#include <stddef.h>

#define VITESSE_MAX_MRPM 100000
#define DELAI_MAX_US     30000U

const regulation_config_t REGULATION_CONFIG_M1 = {
    .kp_milli = 1500,
    .ki_milli = 8000,
    .pente_milli = 987,
    .offset_mrpm = -1119,
    .pwm_max = 60U
};

static bool config_valide(const regulation_config_t *c)
{
    /* Bornes numeriques du module; elles ne valident pas un moteur reel. */
    return c != NULL &&
           c->kp_milli >= 0 && c->kp_milli <= 100000 &&
           c->ki_milli >= 0 && c->ki_milli <= 100000 &&
           c->pente_milli > 0 && c->pente_milli <= 100000 &&
           c->offset_mrpm >= -100000 && c->offset_mrpm <= 100000 &&
           c->pwm_max > 0U && c->pwm_max <= 60U;
}

static int32_t saturer(int64_t valeur, int32_t min, int32_t max)
{
    if (valeur < min) return min;
    if (valeur > max) return max;
    return (int32_t)valeur;
}

bool regulation_init(regulation_t *reg, const regulation_config_t *config)
{
    if (reg == NULL) return false;

    /* Copier les parametres avant de modifier l'instance. */
    if (!config_valide(config)) {
        *reg = (regulation_t){0};
        return false;
    }

    regulation_config_t copie = *config;
    *reg = (regulation_t){0};
    reg->config = copie;
    reg->initialisee = true;
    return true;
}

void regulation_reset(regulation_t *reg)
{
    if (reg != NULL) {
        reg->integrale_milli = 0;
    }
}

static int32_t calcul_ff(const regulation_config_t *c, int32_t consigne_mrpm)
{
    /* Modele N = a * PWM + b ; inverse PWM = (N - b) / a. */
    int64_t numerateur = ((int64_t)consigne_mrpm - c->offset_mrpm) * 1000;
    if (numerateur <= 0) return 0;

    /* Arrondi au milli-point, comme en S10.7/S10.8. */
    int64_t ff = (numerateur + c->pente_milli / 2) / c->pente_milli;
    return saturer(ff, 0, (int32_t)c->pwm_max * 1000);
}

regulation_resultat_t regulation_calculer(regulation_t *reg,
                                          int32_t consigne_mrpm,
                                          int32_t vitesse_mrpm,
                                          uint32_t dt_us)
{
    regulation_resultat_t r = {0};

    if (reg == NULL || !reg->initialisee) return r;

    if (!config_valide(&reg->config) ||
        dt_us > DELAI_MAX_US ||
        consigne_mrpm < 0 || consigne_mrpm > VITESSE_MAX_MRPM ||
        vitesse_mrpm < -VITESSE_MAX_MRPM ||
        vitesse_mrpm > VITESSE_MAX_MRPM) {
        regulation_reset(reg);
        return r;
    }

    r.valide = true;
    r.erreur_mrpm = consigne_mrpm - vitesse_mrpm;

    /* Consigne nulle : eviter toute commande residuelle de l'integrateur. */
    if (consigne_mrpm == 0) {
        regulation_reset(reg);
        return r;
    }

    const regulation_config_t *c = &reg->config;
    const int32_t limite = (int32_t)c->pwm_max * 1000;

    /* 1. Anticipation a partir du modele statique. */
    r.ff_milli = calcul_ff(c, consigne_mrpm);

    /* 2. Correction instantanee : P = Kp * e. */
    r.p_milli = (int32_t)((int64_t)c->kp_milli * r.erreur_mrpm / 1000);

    /* 3. Memoire de l'erreur : I += Ki * e * dt.
       Division par 1000 (Ki) et par 1000000 (temps en us). */
    int64_t increment = (int64_t)c->ki_milli * r.erreur_mrpm * dt_us
                        / 1000000000LL;
    int32_t candidat = saturer((int64_t)reg->integrale_milli + increment,
                               -limite, limite);

    /* 4. Anti-windup conditionnel, identique a la seance 10 :
       bloquer l'integration seulement si elle aggrave la saturation. */
    int64_t commande_candidate = (int64_t)r.ff_milli + r.p_milli + candidat;

    if (!((commande_candidate > limite && r.erreur_mrpm > 0) ||
          (commande_candidate < 0 && r.erreur_mrpm < 0))) {
        reg->integrale_milli = candidat;
    }

    r.i_milli = reg->integrale_milli;

    /* 5. Saturation de FF + P + I puis arrondi au PWM entier. */
    int32_t commande = saturer((int64_t)r.ff_milli + r.p_milli + r.i_milli,
                               0, limite);
    r.pwm_pct = (uint8_t)((commande + 500) / 1000);
    return r;
}