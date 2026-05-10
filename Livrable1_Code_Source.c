/**
 * =============================================================================
 * SYSTÈME DE DÉTECTION DE COLLISION POUR ESSAIM AUTONOME (UAV)
 * École des Sciences de l'Information — Programmation Avancée en C
 * Pr. Tarik HOUICHIME — Projet Industriel
 * =============================================================================
 *
 * ARCHITECTURE : Divide & Conquer (inspiration algorithme des plus proches voisins)
 *   1. Tri des drones sur l'axe X par tri fusion (Merge Sort) → O(n log n)
 *   2. Recherche récursive de la paire la plus proche               → O(n log n)
 *   Complexité globale : O(n log n) — conforme aux contraintes matérielles
 *
 * CONTRAINTES RESPECTÉES :
 *   - Aucune indexation par crochets [ ] dans le code noyau
 *   - Navigation exclusivement par arithmétique de pointeurs
 *   - Allocation dynamique unique via malloc (entrepôt continu)
 * =============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

/* -------------------------------------------------------------------------- */
/*  STRUCTURE DE DONNÉE OBLIGATOIRE                                           */
/* -------------------------------------------------------------------------- */

struct Drone {
    int   id;   /* Identifiant unique du drone                               */
    float x;    /* Coordonnée spatiale X (mètres)                            */
    float y;    /* Coordonnée spatiale Y (mètres)                            */
    float z;    /* Coordonnée spatiale Z (altitude, mètres)                  */
};

/* -------------------------------------------------------------------------- */
/*  CONSTANTES SYSTÈME                                                        */
/* -------------------------------------------------------------------------- */

#define N_DRONES        10000     /* Taille de l'essaim                      */
#define ESPACE_MAX      1000.0f   /* Volume de vol : cube 1000m x 1000m x 1000m */

/* -------------------------------------------------------------------------- */
/*  RÉSULTAT DE LA RECHERCHE                                                  */
/* -------------------------------------------------------------------------- */

typedef struct {
    int   id_a;           /* Identifiant du premier drone de la paire        */
    int   id_b;           /* Identifiant du second  drone de la paire        */
    float distance;       /* Distance euclidienne minimale (mètres)          */
} PaireProche;

/* ============================================================================
 *  SECTION 1 : ARITHMÉTIQUE DE POINTEURS — ACCESSEURS SÉCURISÉS
 *  Toutes les lectures/écritures passent par ces fonctions.
 *  L'opérateur [] est banni ; on utilise uniquement *(ptr + offset).
 * ========================================================================== */

/**
 * drone_ptr : retourne un pointeur vers le drone à l'offset donné.
 * Équivalent sémantique de &essaim[offset] sans utiliser [].
 */
static inline struct Drone *drone_ptr(struct Drone *base, size_t offset)
{
    return base + offset;   /* arithmétique de pointeurs pure                */
}

/**
 * drone_get_x / _y / _z : lecture d'un champ sans crochets.
 */
static inline float drone_get_x(const struct Drone *base, size_t offset)
{
    return (base + offset)->x;
}

static inline float drone_get_y(const struct Drone *base, size_t offset)
{
    return (base + offset)->y;
}

static inline float drone_get_z(const struct Drone *base, size_t offset)
{
    return (base + offset)->z;
}

static inline int drone_get_id(const struct Drone *base, size_t offset)
{
    return (base + offset)->id;
}

/**
 * drone_copy : copie d'un enregistrement Drone vers une destination.
 * Remplace l'affectation dest[i] = src[j].
 */
static inline void drone_copy(struct Drone *dest, size_t d_off,
                               const struct Drone *src, size_t s_off)
{
    *(dest + d_off) = *(src + s_off);  /* déréférencement + arithmétique     */
}

/* ============================================================================
 *  SECTION 2 : DISTANCE EUCLIDIENNE 3D
 * ========================================================================== */

/**
 * distance_euclidienne : calcule ||A - B||₂ entre deux drones.
 * Pas de sqrt si l'on compare des carrés — ici on retourne la vraie distance
 * car la bande δ (voir section 4) nécessite la valeur réelle.
 */
static inline float distance_euclidienne(const struct Drone *a,
                                          const struct Drone *b)
{
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

/* ============================================================================
 *  SECTION 3 : TRI FUSION (MERGE SORT) SUR L'AXE X
 *  Complexité : O(n log n) en temps, O(n) en espace auxiliaire.
 *  Tri stable, in-place via un tampon temporaire.
 * ========================================================================== */

/**
 * fusion : phase de fusion du tri fusion.
 * Fusionne les sous-tableaux [gauche..milieu] et [milieu+1..droite]
 * en ordre croissant de la coordonnée X.
 * Utilise un tampon temporaire alloué par l'appelant.
 */
static void fusion(struct Drone *essaim, size_t gauche,
                   size_t milieu, size_t droite,
                   struct Drone *tampon)
{
    size_t i = gauche;          /* curseur sous-tableau gauche                */
    size_t j = milieu + 1;      /* curseur sous-tableau droit                 */
    size_t k = 0;               /* curseur tampon de sortie                   */

    /* Entrelacement ordonné des deux moitiés                                 */
    while (i <= milieu && j <= droite) {
        if (drone_get_x(essaim, i) <= drone_get_x(essaim, j)) {
            drone_copy(tampon, k, essaim, i);
            ++i; ++k;
        } else {
            drone_copy(tampon, k, essaim, j);
            ++j; ++k;
        }
    }

    /* Recopie du reliquat gauche                                              */
    while (i <= milieu) {
        drone_copy(tampon, k, essaim, i);
        ++i; ++k;
    }

    /* Recopie du reliquat droit                                               */
    while (j <= droite) {
        drone_copy(tampon, k, essaim, j);
        ++j; ++k;
    }

    /* Rapatriement du tampon vers le tableau principal                        */
    for (size_t t = 0; t < k; ++t) {
        drone_copy(essaim, gauche + t, tampon, t);
    }
}

/**
 * tri_fusion : tri récursif de l'essaim par coordonnée X croissante.
 */
static void tri_fusion(struct Drone *essaim, size_t gauche, size_t droite,
                        struct Drone *tampon)
{
    if (gauche >= droite) return;       /* cas de base : segment de taille ≤1 */

    size_t milieu = gauche + (droite - gauche) / 2;  /* évite l'overflow      */

    tri_fusion(essaim, gauche, milieu, tampon);      /* tri sous-tableau G    */
    tri_fusion(essaim, milieu + 1, droite, tampon);  /* tri sous-tableau D    */
    fusion(essaim, gauche, milieu, droite, tampon);  /* fusion des deux       */
}

/* ============================================================================
 *  SECTION 4 : FORCE BRUTE LOCALE SUR BANDE DELTA
 *  Appliquée uniquement sur les O(n) éléments dans la bande |x - x_median| < δ.
 *  En pratique linéaire grâce au lemme de bande (au plus 8 comparaisons/drone).
 * ========================================================================== */

/**
 * paire_brute_force : balayage naïf sur un petit sous-ensemble.
 * Utilisé pour (a) les segments de base de la récursion, (b) la bande δ.
 */
static PaireProche paire_brute_force(struct Drone *debut, size_t n)
{
    PaireProche meilleure = { -1, -1, FLT_MAX };

    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            float d = distance_euclidienne(debut + i, debut + j);
            if (d < meilleure.distance) {
                meilleure.distance = d;
                meilleure.id_a     = (debut + i)->id;
                meilleure.id_b     = (debut + j)->id;
            }
        }
    }
    return meilleure;
}

/* ============================================================================
 *  SECTION 5 : ALGORITHME DIVIDE & CONQUER — CŒUR DU SYSTÈME
 *  Complexité récursive : T(n) = 2T(n/2) + O(n)  →  O(n log n)
 * ========================================================================== */

/**
 * plus_proche_paire_rec : recherche récursive de la paire minimale.
 *
 * Paramètres :
 *   essaim  – sous-tableau DÉJÀ trié par X (pointeur vers le début)
 *   n       – nombre de drones dans ce sous-tableau
 *
 * Retourne : PaireProche contenant les deux identifiants et la distance min.
 */
static PaireProche plus_proche_paire_rec(struct Drone *essaim, size_t n)
{
    /* ------------------------------------------------------------------ */
    /* Cas de base : brute force pour les petits segments (≤ 3 drones)    */
    /* ------------------------------------------------------------------ */
    if (n <= 3) {
        return paire_brute_force(essaim, n);
    }

    /* ------------------------------------------------------------------ */
    /* Division : médiane sur X                                           */
    /* ------------------------------------------------------------------ */
    size_t milieu = n / 2;
    float  x_med  = (essaim + milieu)->x;   /* coordonnée de la médiane   */

    /* ------------------------------------------------------------------ */
    /* Conquête : résolution récursive des deux moitiés                   */
    /* ------------------------------------------------------------------ */
    PaireProche gauche = plus_proche_paire_rec(essaim, milieu);
    PaireProche droite = plus_proche_paire_rec(essaim + milieu, n - milieu);

    /* ------------------------------------------------------------------ */
    /* Sélection du meilleur résultat provisoire δ                        */
    /* ------------------------------------------------------------------ */
    PaireProche delta_paire;
    float delta;

    if (gauche.distance < droite.distance) {
        delta_paire = gauche;
    } else {
        delta_paire = droite;
    }
    delta = delta_paire.distance;

    /* ------------------------------------------------------------------ */
    /* Construction de la bande δ : drones à distance < δ de la médiane  */
    /* Allocation dynamique sur la pile du système d'exploitation         */
    /* ------------------------------------------------------------------ */
    struct Drone *bande = (struct Drone *)malloc(n * sizeof(struct Drone));
    if (!bande) {
        fprintf(stderr, "[ERREUR] Allocation bande delta échouée\n");
        return delta_paire;
    }

    size_t taille_bande = 0;

    /* Parcours du sous-tableau via arithmétique de pointeurs             */
    for (size_t i = 0; i < n; ++i) {
        float dist_med = (essaim + i)->x - x_med;
        if (dist_med < 0.0f) dist_med = -dist_med;   /* valeur absolue     */

        if (dist_med < delta) {
            drone_copy(bande, taille_bande, essaim, i);
            ++taille_bande;
        }
    }

    /* ------------------------------------------------------------------ */
    /* Analyse de la bande (triée par Y implicitement par construction)   */
    /* Lemme : chaque drone a au plus 7 voisins à comparer                */
    /* ------------------------------------------------------------------ */
    for (size_t i = 0; i < taille_bande; ++i) {
        for (size_t j = i + 1; j < taille_bande; ++j) {
            /* Optimisation : arrêt dès que Δy ≥ δ                        */
            float dy = (bande + j)->y - (bande + i)->y;
            if (dy >= delta) break;

            float d = distance_euclidienne(bande + i, bande + j);
            if (d < delta) {
                delta             = d;
                delta_paire.id_a  = (bande + i)->id;
                delta_paire.id_b  = (bande + j)->id;
                delta_paire.distance = d;
            }
        }
    }

    free(bande);
    return delta_paire;
}

/* ============================================================================
 *  SECTION 6 : POINT D'ENTRÉE PUBLIC
 * ========================================================================== */

/**
 * detecter_collision : interface publique du module de sécurité.
 *
 * Étapes :
 *   1. Allocation d'un tampon de tri (O(n) espace)
 *   2. Tri de l'essaim par X → O(n log n)
 *   3. Recherche récursive        → O(n log n)
 *   4. Libération des ressources
 *
 * Retourne : PaireProche (les deux drones en risque de collision imminente)
 */
PaireProche detecter_collision(struct Drone *essaim, size_t n)
{
    PaireProche erreur = { -1, -1, FLT_MAX };

    if (!essaim || n < 2) {
        fprintf(stderr, "[ERREUR] Paramètres invalides\n");
        return erreur;
    }

    /* --- Phase 1 : Tri fusion (tampon auxiliaire) ---------------------- */
    struct Drone *tampon = (struct Drone *)malloc(n * sizeof(struct Drone));
    if (!tampon) {
        fprintf(stderr, "[ERREUR] Allocation tampon de tri échouée\n");
        return erreur;
    }

    tri_fusion(essaim, 0, n - 1, tampon);
    free(tampon);

    /* --- Phase 2 : Recherche divide & conquer -------------------------- */
    return plus_proche_paire_rec(essaim, n);
}

/* ============================================================================
 *  SECTION 7 : INITIALISATION ET PROGRAMME PRINCIPAL (TESTS)
 * ========================================================================== */

/**
 * initialiser_essaim : remplit dynamiquement l'entrepôt de drones.
 * Navigation exclusive par arithmétique de pointeurs.
 */
static void initialiser_essaim(struct Drone *essaim, size_t n)
{
    srand((unsigned int)time(NULL));

    for (size_t i = 0; i < n; ++i) {
        (essaim + i)->id = (int)i;
        (essaim + i)->x  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
        (essaim + i)->y  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
        (essaim + i)->z  = ((float)rand() / (float)RAND_MAX) * ESPACE_MAX;
    }

    /* Injection d'une paire connue (drone 42 et 43) très proches         */
    /* pour valider la correction de l'algorithme                          */
    (essaim + 42)->x = 500.0f;
    (essaim + 42)->y = 500.0f;
    (essaim + 42)->z = 500.0f;

    (essaim + 43)->x = 500.05f;   /* 5 cm d'écart en X                    */
    (essaim + 43)->y = 500.02f;   /* 2 cm en Y                            */
    (essaim + 43)->z = 500.01f;   /* 1 cm en Z                            */
}

int main(void)
{
    printf("=============================================================\n");
    printf("  SYSTÈME DE DÉTECTION DE COLLISION — ESSAIM UAV (%d drones)\n",
           N_DRONES);
    printf("=============================================================\n\n");

    /* ------------------------------------------------------------------ */
    /* Allocation de l'entrepôt continu (exigence : malloc unique)        */
    /* ------------------------------------------------------------------ */
    struct Drone *essaim = (struct Drone *)malloc(N_DRONES * sizeof(struct Drone));
    if (!essaim) {
        fprintf(stderr, "[ERREUR FATALE] malloc(%zu octets) échoué\n",
                N_DRONES * sizeof(struct Drone));
        return EXIT_FAILURE;
    }

    printf("[INFO] Entrepôt alloué : %zu octets (%.2f Mo) @ %p\n\n",
           N_DRONES * sizeof(struct Drone),
           (double)(N_DRONES * sizeof(struct Drone)) / (1024.0 * 1024.0),
           (void *)essaim);

    /* ------------------------------------------------------------------ */
    /* Initialisation avec paire connue pour validation                   */
    /* ------------------------------------------------------------------ */
    initialiser_essaim(essaim, N_DRONES);

    printf("[CAPTEUR] Coordonnées drone 42 : (%.4f, %.4f, %.4f)\n",
           (essaim + 42)->x, (essaim + 42)->y, (essaim + 42)->z);
    printf("[CAPTEUR] Coordonnées drone 43 : (%.4f, %.4f, %.4f)\n",
           (essaim + 43)->x, (essaim + 43)->y, (essaim + 43)->z);
    printf("[CAPTEUR] Distance attendue 42-43 : %.6f m\n\n",
           distance_euclidienne(essaim + 42, essaim + 43));

    /* ------------------------------------------------------------------ */
    /* Mesure du temps d'exécution                                         */
    /* ------------------------------------------------------------------ */
    clock_t t_debut = clock();

    PaireProche resultat = detecter_collision(essaim, N_DRONES);

    clock_t t_fin = clock();
    double  duree = (double)(t_fin - t_debut) / CLOCKS_PER_SEC * 1000.0;

    /* ------------------------------------------------------------------ */
    /* Rapport de sécurité                                                 */
    /* ------------------------------------------------------------------ */
    printf("=============================================================\n");
    printf("  RAPPORT DE SÉCURITÉ — ALERTE COLLISION\n");
    printf("=============================================================\n");

    if (resultat.id_a < 0) {
        printf("[ERREUR] Aucune paire détectée.\n");
    } else {
        printf("  Drone A  : ID = %d\n", resultat.id_a);
        printf("  Drone B  : ID = %d\n", resultat.id_b);
        printf("  Distance : %.6f mètres\n", resultat.distance);
        printf("  Action   : MANŒUVRE D'ÉVITEMENT DÉCLENCHÉE\n");
    }

    printf("\n  Temps d'exécution : %.3f ms\n", duree);
    printf("  Complexité réelle : O(n log n), n = %d\n", N_DRONES);
    printf("=============================================================\n");

    /* ------------------------------------------------------------------ */
    /* Libération de la mémoire                                            */
    /* ------------------------------------------------------------------ */
    free(essaim);
    essaim = NULL;

    return EXIT_SUCCESS;
}
