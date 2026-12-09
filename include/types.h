#ifndef TYPES_H
#define TYPES_H

#include <stdbool.h>

// Paramètres généraux de la simulation
#define NB_ROBOTS 2
#define CAPACITE_MAX_ROBOT 3
#define NB_TYPES_DECHETS 4

// Dimensions de la réserve
#define LIGNES 27
#define COLONNES 32

// Types de cases de la réserve (Case.terrain)
#define CASE_LIBRE 0
#define CASE_OBSTACLE 1
#define CASE_CENTRE_COLLECTE 2
#define CASE_STATION_RECHARGE 3

// États d'un déchet (Case.etat_dechet)
#define DECHET_AUCUN 0
#define DECHET_CACHE 1
#define DECHET_DETECTE 2

// Coordonnées 2D d'un élément
typedef struct {
    int x; // Colonne : [0, COLONNES - 1]
    int y; // Ligne   : [0, LIGNES - 1]
} Position;

// Types de déchets
typedef enum {
    VERRE,
    PLASTIQUE,
    METAL,
    PAPIER
} TypeDechet;

// Représentation d'une case unique de la réserve
typedef struct {
    int terrain;            // 0 = libre, 1 = obstacle, 2 = centre de collecte, 3 = station de recharge
    int etat_dechet;        // 0 = aucun, 1 = déchet caché, 2 = déchet détecté
    TypeDechet type_dechet; // Type de déchet
} Case;

// Drone de surveillance aérien
typedef struct {
    Position pos;              // Position actuelle du drone sur la grille
    int batterie;              // Niveau de batterie du drone
    int batterie_max;          // Niveau de batterie maximum du drone
    bool en_recharge;          // true tant que le drone doit rentrer et recharger à 100 %
    int ligne_patrouille;      // Ligne horizontale courante du balayage automatique
    int dir_patrouille;        // Sens horizontal du balayage (+1 droite, -1 gauche)
    int sens_vertical;         // Sens vertical du balayage (+1 bas, -1 haut)
    Position cible_patrouille; // Point de passage visé par BFS en mode automatique
} Drone;

// Robot terrestre de collecte
typedef struct {
    Position pos;                              // Position actuelle du robot au sol
    int charge_actuelle;                       // 0 au départ, <= capacite_max
    int capacite_max;                          // Fixé à CAPACITE_MAX_ROBOT dans init_simulation
    int batterie;                              // Niveau de batterie du robot
    int batterie_max;                          // Niveau de batterie maximum du robot
    bool en_recharge;                          // true tant que le robot doit rentrer et recharger à 100 %
    TypeDechet inventaire[CAPACITE_MAX_ROBOT]; // Types des déchets collectés
    Position cible;                            // Case visée en mode automatique (coopération)
    bool a_une_cible;                          // true si le robot a déjà un déchet assigné
} Robot;

// Statistiques de la simulation
typedef struct {
    int dechets_collectes;
    int dechets_detectes;
    int plastique_collecte;
    int metal_collecte;
    int papier_collecte;
    int verre_collecte;
    int score;
} Statistiques;

// Structure globale regroupant tout l'état de la simulation
typedef struct {
    Case grille[LIGNES][COLONNES];
    Drone drone;
    Robot robots[NB_ROBOTS];
    bool mode_automatique; // false = mode manuel, true = mode automatique
    int robot_actif;       // Indice du robot piloté en mode manuel [0, NB_ROBOTS - 1]
    int tour_actuel;
    bool en_cours;
    Statistiques stats;
} Simulation;

#endif // TYPES_H