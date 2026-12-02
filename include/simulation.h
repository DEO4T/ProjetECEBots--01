#ifndef SIMULATION_H
#define SIMULATION_H

#include "types.h"

// Initialisation
void init_simulation(Simulation *sim);
void init_grille(Simulation *sim);

// Gestion des modes (Manuel / Automatique)
void basculer_mode_simulation(Simulation *sim);
void executer_tour_automatique(Simulation *sim);

// Déplacements et collisions
bool deplacer_drone(Simulation *sim, int dx, int dy);
bool deplacer_robot(Simulation *sim, int id_robot, int dx, int dy);

// Règles du jeu de base
void detecter_dechets_autour_drone(Simulation *sim);
void generer_dechet_aleatoire(Simulation *sim);
bool ramasser_dechet_robot(Simulation *sim, int id_robot);
bool deposer_dechets_centre(Simulation *sim, int id_robot);

// Extensions (Maxence)
void gerer_extensions(Simulation *sim);
int calculer_points_dechet(TypeDechet type);

// Cycle de simulation
void mettre_a_jour_simulation(Simulation *sim);

#endif // SIMULATION_H