#ifndef TYPES_H
#define TYPES_H
#define CAPACITE_MAX_ROBOT 3
#define NB_TYPES_DECHETS 4

#include <stdbool.h>

// Dimensions de la réserve
#define LIGNES 32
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
    PAPIER,
} TypeDechet;

// Représentation d'une case unique de la réserve
typedef struct {
    int terrain;     // 0 = libre, 1 = obstacle, 2 = centre de collecte, 3 = station de recharge
    int etat_dechet; // 0 = aucun, 1 = déchet caché, 2 = déchet détecté
    TypeDechet type_dechet; // Type de déchet
} Case;

// Drone de surveillance aérien
typedef struct {
    Position pos;    // Position actuelle du drone sur la grille
    int batterie;    // Niveau de batterie du drone 
    int batterie_max; // Niveau de batterie maximum du drone 
} Drone;

// Robot terrestre de collecte
typedef struct {
    Position pos;        // Position actuelle du robot au sol
    int charge_actuelle; // 0 au départ, <= capacite_max
    int capacite_max;    // Fixé à 3 dans init_simulation
    int batterie;    // Niveau de batterie du robot
    int batterie_max; // Niveau de batterie maximum du robot
    TypeDechet inventaire[CAPACITE_MAX_ROBOT]; // Tableau pour stocker les types de déchets collectés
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
    Robot robot;
    int tour_actuel;
    bool en_cours;
    Statistiques stats; 
} Simulation;

#endif // TYPES_H