
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

/* Chaque drone est représenté par son identifiant et ses coordonnées 3D.*/
struct Drone {
    int   id;   /* Identifiant unique du drone (0 à N-1) */
    float x;    /* Coordonnée spatiale X (axe de tri principal) */
    float y;    /* Coordonnée spatiale Y */
    float z;    /* Coordonnée spatiale Z */
};

#define N_DRONES    10000       /* Taille de l'essaim */
#define ESPACE_MAX  1000.0f     /* Borne de l'espace aérien (mètres) */

/* FONCTION : distance_euclidienne_3D*/

float distance_euclidienne_3D(const struct Drone *a, const struct Drone *b) {
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

/* FONCTION : echanger_drones*/

void echanger_drones(struct Drone *a, struct Drone *b) {
    struct Drone temp = *a;  /* Copie complète de la structure (16 octets) */
    *a = *b;
    *b = temp;
}

/* FONCTION : partition_quicksort */

struct Drone* partition_quicksort(struct Drone *debut, struct Drone *fin) {
    /* Choix du pivot : dernier élément du sous-tableau */
    float pivot_x = fin->x;
    struct Drone *i = debut;
    struct Drone *j = debut;

    /*
     * Pour chaque élément j :
     *   - si j->x <= pivot_x : on l'échange avec i, puis on avance i
     *   - sinon : on laisse j avancer sans rien faire
     * À la fin, i pointe sur la position correcte du pivot.
     */

    while (j < fin) {
        if (j->x <= pivot_x) {
            echanger_drones(i, j);  /* Place l'élément dans la zone "petits" */
            i++;                    /* Avance la frontière des petits */
        }
        j++;  /* Passe au drone suivant */
    }

    /* Place le pivot à sa position définitive */
    echanger_drones(i, fin);
    return i;  /* Retourne l'adresse du pivot */
}

/*FONCTION : quicksort_par_x */

void quicksort_par_x(struct Drone *debut, struct Drone *fin) {
    if (debut < fin) {
        /* Partitionne et récupère la position du pivot */
        struct Drone *pivot = partition_quicksort(debut, fin);

        /* Appels récursifs sur les deux moitiés.*/
        quicksort_par_x(debut, pivot - 1);   /* Sous-tableau gauche */
        quicksort_par_x(pivot + 1, fin);     /* Sous-tableau droit  */
    }
}

/*FONCTION : sweepline_paire_minimale
 * PARAMÈTRES :
 *   essaim — pointeur vers le bloc mémoire de l'essaim (trié par X)
 *   n      — nombre de drones
 *   out_a  — [sortie] pointeur vers le premier drone de la paire minimale
 *   out_b  — [sortie] pointeur vers le second drone de la paire minimale
 *
 * RETOUR : distance minimale trouvée */

float sweepline_paire_minimale(struct Drone *essaim, int n,
                                struct Drone **out_a, struct Drone **out_b) {

    if (n < 2) {
        fprintf(stderr, "[ERREUR] L'essaim doit contenir au minimum 2 drones.\n");
        *out_a = NULL;
        *out_b = NULL;
        return FLT_MAX;
    }

    float delta_courant = FLT_MAX;  /* Seuil de collision dynamique */
    long long comparaisons = 0;     /* Compteur de comparaisons effectives */

    *out_a = NULL;
    *out_b = NULL;


    for (int i = 0; i < n - 1; i++) {
        struct Drone *drone_i = essaim + i;  /* Pointeur sur le drone i */

        /*
         * Boucle interne : compare drone_i avec les suivants.
         * PRUNING : dès que l'écart X seul dépasse delta_courant, STOP.
         *
         * Preuve du pruning :
         *   dist_3D² = (xj-xi)² + (yj-yi)² + (zj-zi)²
         *            >= (xj-xi)²
         *   Donc si (xj - xi) >= delta_courant → dist_3D >= delta_courant
         *   → cette paire ne peut pas améliorer le minimum → STOP
         */
        for (int j = i + 1; j < n; j++) {
            struct Drone *drone_j = essaim + j;  

            /* Condition de pruning : écart X seul suffit à éliminer la paire */
            float ecart_x = drone_j->x - drone_i->x;
            if (ecart_x >= delta_courant) {
                break;  /* Tous les j suivants auront un écart X encore plus grand */
            }

            /* Calcul de la distance 3D complète (uniquement si nécessaire) */
            float dist = distance_euclidienne_3D(drone_i, drone_j);
            comparaisons++;

            /* Mise à jour du minimum et stockage des pointeurs directs */
            if (dist < delta_courant) {
                delta_courant = dist;
                *out_a = drone_i;  
                *out_b = drone_j;  
            }
        }
    }

    printf("[AUDIT] Comparaisons 3D effectuées : %lld (sur %lld possibles)\n",
           comparaisons, (long long)(n - 1) * n / 2);
    printf("[AUDIT] Ratio de réduction : %.1f%%\n",
           100.0 * (1.0 - (double)comparaisons / ((double)(n-1)*n/2)));

    return delta_courant;
}

/* FONCTION : generer_essaim*/

void generer_essaim(struct Drone *essaim, int n) {
    /* CORRECTION : XOR avec clock() pour plus de variabilité */
    srand((unsigned int)time(NULL) ^ (unsigned int)clock());

    for (int i = 0; i < n; i++) {
        struct Drone *d = essaim + i;  /* Arithmétique de pointeurs */
        d->id = i;
        d->x  = ((float)rand() / RAND_MAX) * ESPACE_MAX;
        d->y  = ((float)rand() / RAND_MAX) * ESPACE_MAX;
        d->z  = ((float)rand() / RAND_MAX) * ESPACE_MAX;
    }
}

/* FONCTION : afficher_drone*/

void afficher_drone(const struct Drone *d) {
    printf("  Drone #%05d | X=%.4f | Y=%.4f | Z=%.4f\n",
           d->id, d->x, d->y, d->z);
}

/*PROGRAMME PRINCIPAL*/

int main(void) {
    printf("  SYSTÈME DE DÉTECTION DE COLLISION — ESSAIM UAV\n");
    printf("  N = %d drones | Architecture Sweepline O(n log n)\n", N_DRONES);

    /* ÉTAPE 1 : ALLOCATION DYNAMIQUE — Bloc mémoire continu unique
     * malloc alloue N_DRONES structures Drone contiguës en mémoire (tas).
     * C'est le seul appel malloc — un entrepôt monolithique. */

    struct Drone *essaim = (struct Drone *)malloc(N_DRONES * sizeof(struct Drone));

    if (essaim == NULL) {
        fprintf(stderr, "[ERREUR CRITIQUE] Échec malloc — mémoire insuffisante.\n");
        return EXIT_FAILURE;
    }

    printf("[MEM] Bloc alloué : %lu octets à l'adresse %p\n",
           (unsigned long)(N_DRONES * sizeof(struct Drone)), (void *)essaim);
    printf("[MEM] Adresse début : %p | Adresse fin : %p\n\n",
           (void *)essaim,
           (void *)(essaim + N_DRONES - 1));

    /* ÉTAPE 2 : GÉNÉRATION DES DONNÉES
     * Initialisation aléatoire des coordonnées 3D via arithmétique de pointeurs.
     * CORRECTION : meilleure entropie avec time ^ clock.*/

    printf("[GEN] Génération de %d drones...\n", N_DRONES);
    generer_essaim(essaim, N_DRONES);
    printf("[GEN] Génération terminée.\n\n");

    /*  ÉTAPE 3 : TRI PAR COORDONNÉE X — Quicksort O(n log n)
     * Trie l'essaim par X croissant pour préparer le sweepline.
     * Accès via arithmétique : (essaim + N_DRONES - 1) = dernier élément.*/

    printf("[TRI] Quicksort par coordonnée X en cours...\n");
    clock_t debut_tri = clock();

    quicksort_par_x(essaim, essaim + N_DRONES - 1);

    clock_t fin_tri = clock();
    double temps_tri = (double)(fin_tri - debut_tri) / CLOCKS_PER_SEC * 1000.0;
    printf("[TRI] Terminé en %.2f ms\n\n", temps_tri);

    /* ÉTAPE 4 : SWEEPLINE — Détection de la paire minimale
     * Parcours linéaire avec pruning sur l'axe X.
     * linéaire O(n) après coup. */

    printf("[SWEEP] Recherche de la paire la plus proche...\n");
    clock_t debut_sweep = clock();

    struct Drone *drone_a = NULL;
    struct Drone *drone_b = NULL;
    float dist_min = sweepline_paire_minimale(essaim, N_DRONES, &drone_a, &drone_b);

    clock_t fin_sweep = clock();
    double temps_sweep = (double)(fin_sweep - debut_sweep) / CLOCKS_PER_SEC * 1000.0;
    printf("[SWEEP] Terminé en %.2f ms\n\n", temps_sweep);

    /* ÉTAPE 5 : RÉSULTAT — Affichage de la paire critique*/

    printf("  RÉSULTAT : PAIRE DE DRONES EN DANGER DE COLLISION\n");

    if (drone_a != NULL) afficher_drone(drone_a);
    if (drone_b != NULL) afficher_drone(drone_b);

    printf("\n  Distance minimale : %.6f mètres\n", dist_min);
    printf("  Temps total      : %.2f ms\n", temps_tri + temps_sweep);
    printf("\n  [ALERTE] Manœuvre d'évitement déclenchée !\n");

    /* ÉTAPE 6 : LIBÉRATION DE LA MÉMOIRE
     * Un seul free pour l'unique bloc malloc.*/

    free(essaim);
    essaim = NULL;  /* Bonne pratique : évite un pointeur dangling */

    printf("\n[MEM] Bloc libéré. Système prêt pour le prochain cycle.\n");
    return EXIT_SUCCESS;
}

