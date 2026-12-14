/*
 * ia_policy.c - Politique IA : reseau PPO 20 -> 64 (tanh) -> 64 (tanh) -> 6, action = argmax.
 *
 * Inference ecrite a la main, sans la bibliotheque X-CUBE-AI (gain Flash ~24 Ko).
 * Poids int8 + une echelle float par neurone : components/ai/robot_poids_int8.h (~6 Ko).
 *   y[j] = ECHELLE[j] * somme_i( POIDS[j*N_ENTREES + i] * x[i] ) + BIAIS[j]
 * Valide sur PC contre l'ONNX : 20/20 vecteurs de test, 97,8 % des decisions identiques
 * sur 5000 situations, et 91/100 parties gagnees en simulation (92/100 en float32).
 */
#include "ia_policy.h"
#include "robot_poids_int8.h"
#include "stm32g4xx.h"   /* CMSIS seulement : compteur de cycles DWT pour l'autotest */
#include <math.h>
#include <stdio.h>

/* Une couche dense : sortie[j] = echelle[j] * (W[j,:] . entree) + biais[j], puis tanh si demande */
static void couche(const int8_t *W, const float *echelle, const float *biais,
                   const float *entree, int n_in, float *sortie, int n_out, int avec_tanh)
{
    for (int j = 0; j < n_out; j++) {
        const int8_t *ligne = &W[j * n_in];
        float acc = 0.0f;
        for (int i = 0; i < n_in; i++) {
            acc += (float)ligne[i] * entree[i];
        }
        float y = echelle[j] * acc + biais[j];
        sortie[j] = avec_tanh ? tanhf(y) : y;
    }
}

int ia_policy_init(void)
{
    return 0;   /* plus rien a creer : les poids sont des constantes en Flash */
}

/* noipa : empeche GCC de "deviner" que la fonction est pure et de la deplacer
 * hors de la zone chronometree de l'autotest. */
__attribute__((noipa))
int ia_policy_decider(const float obs[IA_N_ENTREES])
{
    float h1[C1_N_SORTIES];
    float h2[C2_N_SORTIES];
    float scores[SORTIE_N_SORTIES];

    couche(C1_POIDS, C1_ECHELLE, C1_BIAIS, obs, C1_N_ENTREES, h1, C1_N_SORTIES, 1);
    couche(C2_POIDS, C2_ECHELLE, C2_BIAIS, h1,  C2_N_ENTREES, h2, C2_N_SORTIES, 1);
    couche(SORTIE_POIDS, SORTIE_ECHELLE, SORTIE_BIAIS, h2, SORTIE_N_ENTREES,
           scores, SORTIE_N_SORTIES, 0);

    int meilleure = 0;
    for (int i = 1; i < IA_N_ACTIONS; i++) {
        if (scores[i] > scores[meilleure]) meilleure = i;
    }
    return meilleure;
}
/* ------------------------------------------------------------------------- */
/* Autotest : observations de Simulation/test_vecteurs_obs.csv                */
/* ------------------------------------------------------------------------- */

#define N_TESTS 20

static const float k_obs[N_TESTS][IA_N_ENTREES] = {
    { 1.913069f, -0.761468f, 0.300000f, 0.000000f, 1.164145f, 1.387295f, 1.377577f, 1.118338f, 1.399375f, 1.750475f, 1.840186f, 1.765520f, 0.996589f, 0.698386f, 0.599100f, 0.591380f, 0.604683f, 0.259320f, 0.273153f, 1.095896f },
    { 1.904041f, -0.718013f, 0.300000f, 0.000000f, 1.164145f, 1.387295f, 1.377577f, 1.118338f, 1.399375f, 1.750475f, 1.840186f, 1.765520f, 0.996589f, 0.698386f, 0.599100f, 0.591380f, 0.604683f, 0.259320f, 0.273153f, 1.095896f },
    { 1.894645f, -0.674369f, 0.300000f, 0.000000f, 1.147025f, 1.357346f, 1.426535f, 1.343605f, 1.138389f, 1.620369f, 1.828504f, 1.784179f, 1.181612f, 0.746878f, 0.613907f, 0.571515f, 0.594602f, 0.643051f, 0.284180f, 1.103139f },
    { 1.884897f, -0.630525f, 0.300000f, 0.000000f, 1.147025f, 1.357346f, 1.426535f, 1.343605f, 1.138389f, 1.620369f, 1.828504f, 1.784179f, 1.181612f, 0.746878f, 0.613907f, 0.571515f, 0.594602f, 0.643051f, 0.284180f, 1.103139f },
    { 1.874815f, -0.586471f, 0.300000f, 0.000000f, 1.153106f, 1.307778f, 1.476135f, 1.349487f, 1.109764f, 1.560333f, 1.802213f, 1.778338f, 1.368638f, 0.801192f, 0.627004f, 0.577348f, 0.579412f, 0.648055f, 0.302132f, 1.133432f },
    { 1.864417f, -0.542197f, 0.300000f, 0.000000f, 1.153106f, 1.307778f, 1.476135f, 1.349487f, 1.109764f, 1.560333f, 1.802213f, 1.778338f, 1.368638f, 0.801192f, 0.627004f, 0.577348f, 0.579412f, 0.648055f, 0.302132f, 1.133432f },
    { 1.851584f, -0.546377f, 0.300000f, 0.000000f, 1.162363f, 1.280471f, 1.487202f, 1.348850f, 1.089428f, 1.507494f, 1.813013f, 1.747478f, 1.498208f, 0.818703f, 0.643625f, 0.564447f, 0.585733f, 0.629941f, 0.328445f, 0.337007f },
    { 1.840915f, -0.501921f, 0.300000f, 0.000000f, 1.162363f, 1.280471f, 1.487202f, 1.348850f, 1.089428f, 1.507494f, 1.813013f, 1.747478f, 1.498208f, 0.818703f, 0.643625f, 0.564447f, 0.585733f, 0.629941f, 0.328445f, 0.337007f },
    { 1.827780f, -0.505869f, 0.300000f, 0.000000f, 1.197341f, 1.326224f, 1.493400f, 1.339981f, 1.095123f, 1.480733f, 1.778069f, 1.717783f, 1.691457f, 0.859058f, 0.652197f, 0.572672f, 0.586750f, 0.612139f, 0.341439f, 0.344399f },
    { 1.814673f, -0.509875f, 0.300000f, 0.000000f, 1.197341f, 1.326224f, 1.493400f, 1.339981f, 1.095123f, 1.480733f, 1.778069f, 1.717783f, 1.691457f, 0.859058f, 0.652197f, 0.572672f, 0.586750f, 0.612139f, 0.341439f, 0.344399f },
    { 1.801596f, -0.513938f, 0.300000f, 0.000000f, 1.248893f, 1.328604f, 1.460961f, 1.394512f, 1.113379f, 1.493262f, 1.745649f, 1.694453f, 1.664265f, 0.880357f, 0.660361f, 0.582633f, 0.584875f, 0.631589f, 0.382029f, 0.373684f },
    { 1.788549f, -0.518061f, 0.300000f, 0.000000f, 1.248893f, 1.328604f, 1.460961f, 1.394512f, 1.113379f, 1.493262f, 1.745649f, 1.694453f, 1.664265f, 0.880357f, 0.660361f, 0.582633f, 0.584875f, 0.631589f, 0.382029f, 0.373684f },
    { 1.775533f, -0.522245f, 0.300000f, 0.000000f, 1.257684f, 1.375598f, 1.508428f, 1.332539f, 1.052460f, 1.477290f, 1.714018f, 1.686471f, 1.660099f, 0.871569f, 0.643938f, 0.582106f, 0.581879f, 0.626962f, 0.741056f, 0.396970f },
    { 1.764710f, -0.477794f, 0.300000f, 0.000000f, 1.257684f, 1.375598f, 1.508428f, 1.332539f, 1.052460f, 1.477290f, 1.714018f, 1.686471f, 1.660099f, 0.871569f, 0.643938f, 0.582106f, 0.581879f, 0.626962f, 0.741056f, 0.396970f },
    { 1.751403f, -0.481732f, 0.300000f, 0.000000f, 1.288301f, 1.389233f, 1.506721f, 1.352739f, 1.097230f, 1.465306f, 1.693385f, 1.657287f, 1.607020f, 0.938268f, 0.659885f, 0.588648f, 0.585877f, 0.619760f, 0.752574f, 0.431161f },
    { 1.738124f, -0.485730f, 0.300000f, 0.000000f, 1.288301f, 1.389233f, 1.506721f, 1.352739f, 1.097230f, 1.465306f, 1.693385f, 1.657287f, 1.607020f, 0.938268f, 0.659885f, 0.588648f, 0.585877f, 0.619760f, 0.752574f, 0.431161f },
    { 1.724873f, -0.489790f, 0.300000f, 0.000000f, 1.289085f, 1.419224f, 1.541891f, 1.385687f, 1.068020f, 1.424965f, 1.672217f, 1.566760f, 1.603332f, 0.939933f, 0.656064f, 0.598546f, 0.588637f, 0.623914f, 0.785423f, 0.458524f },
    { 1.711652f, -0.493913f, 0.300000f, 0.000000f, 1.289085f, 1.419224f, 1.541891f, 1.385687f, 1.068020f, 1.424965f, 1.672217f, 1.566760f, 1.603332f, 0.939933f, 0.656064f, 0.598546f, 0.588637f, 0.623914f, 0.785423f, 0.458524f },
    { 1.698459f, -0.498100f, 0.300000f, 0.000000f, 1.344366f, 1.404223f, 1.522112f, 1.334260f, 1.076124f, 1.399169f, 1.654692f, 1.578436f, 1.560857f, 0.946753f, 0.674555f, 0.606007f, 0.576705f, 0.629975f, 0.812048f, 0.478720f },
    { 1.687489f, -0.453654f, 0.300000f, 0.000000f, 1.344366f, 1.404223f, 1.522112f, 1.334260f, 1.076124f, 1.399169f, 1.654692f, 1.578436f, 1.560857f, 0.946753f, 0.674555f, 0.606007f, 0.576705f, 0.629975f, 0.812048f, 0.478720f },
};

/* Actions attendues (Simulation/test_vecteurs_actions.csv, calculees par PyTorch en float32) */
static const uint8_t k_actions[N_TESTS] = {
    2, 2, 2, 2, 2, 0, 2, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 2, 0
};

int ia_policy_autotest(void)
{
    if (ia_policy_init() != 0) {
        printf("IA : echec creation du reseau\r\n");
        return 0;
    }

    /* Compteur de cycles du Cortex-M4 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    int ok = 0;
    uint32_t cycles_max = 0;
    printf("IA autotest : obtenu / attendu\r\n");
    for (int t = 0; t < N_TESTS; t++) {
        uint32_t c0 = DWT->CYCCNT;
        int a = ia_policy_decider(k_obs[t]);
        uint32_t dc = DWT->CYCCNT - c0;
        if (dc > cycles_max) cycles_max = dc;
        if (a == k_actions[t]) ok++;
        printf("  %2d : %d / %d %s\r\n", t, a, k_actions[t], (a == k_actions[t]) ? "ok" : "DIFFERENT");
    }
    uint32_t us = cycles_max / (SystemCoreClock / 1000000U);
    printf("IA : %d/%d identiques, pire temps = %lu cycles (%lu us a %lu MHz)\r\n",
           ok, N_TESTS, (unsigned long)cycles_max, (unsigned long)us,
           (unsigned long)(SystemCoreClock / 1000000U));
    return ok;
}
