#include <stdlib.h>
#include "simulation.h"

/*
 * La simulation ne fait aucun affichage.
 * Les informations sont accessibles dans la structure Simulation.
 */

#define BATTERIE_MAX 100
#define SEUIL_ALERTE 30
#define SEUIL_RETOUR_MIN 10
#define MARGE_SECURITE_RETOUR 5

#define COUT_DEPLACEMENT_DRONE 0.5
#define COUT_DETECTION_DRONE 1
#define COUT_DEPLACEMENT_ROBOT 0.5
#define COUT_COLLECTE_ROBOT 1

static int limiter_batterie(int valeur, int maximum)
{
    if (valeur < 0) return 0;
    if (valeur > maximum) return maximum;
    return valeur;
}

static void consommer_batterie_drone(Simulation *sim, int cout)
{
    sim->drone.batterie =
        limiter_batterie(sim->drone.batterie - cout,
                         sim->drone.batterie_max);
}

static void consommer_batterie_robot(Simulation *sim, int cout)
{
    sim->robot.batterie =
        limiter_batterie(sim->robot.batterie - cout,
                         sim->robot.batterie_max);
}

/*
 * Calcule via BFS le premier pas (dx, dy) et la distance en cases
 * jusqu'à la station de recharge (retourne -1 si inaccessible).
 */
static int calculer_pas_et_distance_station(const Simulation *sim,
                                            Position depart,
                                            int *dx, int *dy)
{
    int distance[LIGNES][COLONNES];
    Position precedent[LIGNES][COLONNES];
    Position file[LIGNES * COLONNES];

    for (int y = 0; y < LIGNES; y++) {
        for (int x = 0; x < COLONNES; x++) {
            distance[y][x] = -1;
        }
    }

    int debut = 0;
    int fin = 0;

    const int directions[4][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1}
    };

    Position cible = {COLONNES - 1, LIGNES - 1};

    if (depart.x == cible.x && depart.y == cible.y) {
        *dx = 0;
        *dy = 0;
        return 0;
    }

    file[fin++] = depart;
    distance[depart.y][depart.x] = 0;

    while (debut < fin) {
        Position p = file[debut++];

        for (int i = 0; i < 4; i++) {
            int nx = p.x + directions[i][0];
            int ny = p.y + directions[i][1];

            if (nx < 0 || nx >= COLONNES || ny < 0 || ny >= LIGNES)
                continue;

            if (distance[ny][nx] != -1 ||
                sim->grille[ny][nx].terrain == CASE_OBSTACLE)
                continue;

            Position suivant = {nx, ny};
            precedent[ny][nx] = p;
            distance[ny][nx] = distance[p.y][p.x] + 1;

            if (nx == cible.x && ny == cible.y) {
                Position cur = cible;

                while (!(precedent[cur.y][cur.x].x == depart.x &&
                         precedent[cur.y][cur.x].y == depart.y)) {
                    cur = precedent[cur.y][cur.x];
                }

                *dx = cur.x - depart.x;
                *dy = cur.y - depart.y;
                return distance[ny][nx];
            }

            file[fin++] = suivant;
        }
    }

    return -1;
}

/* Indique si l'engin doit rentrer immédiatement à la station. */
static bool doit_retourner_station(const Simulation *sim,
                                   Position pos, int batterie, int cout_dep)
{
    if (sim->grille[pos.y][pos.x].terrain == CASE_STATION_RECHARGE) {
        return false;
    }

    int dx, dy;
    int dist = calculer_pas_et_distance_station(sim, pos, &dx, &dy);

    if (dist < 0) {
        return batterie <= SEUIL_RETOUR_MIN;
    }

    int seuil = dist * cout_dep + MARGE_SECURITE_RETOUR;
    if (seuil < SEUIL_RETOUR_MIN) {
        seuil = SEUIL_RETOUR_MIN;
    }

    return batterie <= seuil;
}

void init_simulation(Simulation *sim)
{
    sim->tour_actuel = 0;
    sim->en_cours = true;

    sim->stats.dechets_collectes = 0;
    sim->stats.dechets_detectes = 0;

    sim->drone.pos.x = 1;
    sim->drone.pos.y = 1;
    sim->drone.batterie_max = BATTERIE_MAX;
    sim->drone.batterie = BATTERIE_MAX;

    sim->robot.pos.x = 2;
    sim->robot.pos.y = 2;
    sim->robot.charge_actuelle = 0;
    sim->robot.capacite_max = CAPACITE_MAX_ROBOT;
    sim->robot.batterie_max = BATTERIE_MAX;
    sim->robot.batterie = BATTERIE_MAX;

    sim->stats.dechets_collectes = 0;
    sim->stats.dechets_detectes = 0;
    sim->stats.plastique_collecte = 0;
    sim->stats.metal_collecte = 0;
    sim->stats.papier_collecte = 0;
    sim->stats.verre_collecte = 0;
    sim->stats.score = 0;
    init_grille(sim);

    for (int i = 0; i < 3; i++) {
        generer_dechet_aleatoire(sim);
    }
}

void init_grille(Simulation *sim)
{
    for (int y = 0; y < LIGNES; y++) {
        for (int x = 0; x < COLONNES; x++) {
            sim->grille[y][x].terrain = CASE_LIBRE;
            sim->grille[y][x].etat_dechet = DECHET_AUCUN;
            sim->grille[y][x].type_dechet = PLASTIQUE;
        }
    }

    sim->grille[0][0].terrain = CASE_CENTRE_COLLECTE;
    sim->grille[LIGNES - 1][COLONNES - 1].terrain = CASE_STATION_RECHARGE;

    for (int x = 8; x <= 14; x++)
        sim->grille[5][x].terrain = CASE_OBSTACLE;

    for (int y = 10; y <= 18; y++)
        sim->grille[y][22].terrain = CASE_OBSTACLE;

    sim->grille[12][10].terrain = CASE_OBSTACLE;
    sim->grille[12][11].terrain = CASE_OBSTACLE;
    sim->grille[13][10].terrain = CASE_OBSTACLE;
}

bool deplacer_drone(Simulation *sim, int dx, int dy)
{
    int nx = sim->drone.pos.x + dx;
    int ny = sim->drone.pos.y + dy;

    /* Bloque le pilotage manuel si retour auto actif ou recharge en cours */
    if (doit_retourner_station(sim, sim->drone.pos,
                               sim->drone.batterie, COUT_DEPLACEMENT_DRONE))
        return false;

    if (sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain == CASE_STATION_RECHARGE &&
        sim->drone.batterie < SEUIL_ALERTE)
        return false;

    if (nx < 0 || nx >= COLONNES || ny < 0 || ny >= LIGNES)
        return false;

    if (sim->grille[ny][nx].terrain == CASE_OBSTACLE)
        return false;

    if (sim->drone.batterie < COUT_DEPLACEMENT_DRONE)
        return false;

    sim->drone.pos.x = nx;
    sim->drone.pos.y = ny;

    consommer_batterie_drone(sim, COUT_DEPLACEMENT_DRONE);
    detecter_dechets_autour_drone(sim);

    return true;
}

bool deplacer_robot(Simulation *sim, int dx, int dy)
{
    int nx = sim->robot.pos.x + dx;
    int ny = sim->robot.pos.y + dy;

    /* Bloque le pilotage manuel si retour auto actif ou recharge en cours */
    if (doit_retourner_station(sim, sim->robot.pos,
                               sim->robot.batterie, COUT_DEPLACEMENT_ROBOT))
        return false;

    if (sim->grille[sim->robot.pos.y][sim->robot.pos.x].terrain == CASE_STATION_RECHARGE &&
        sim->robot.batterie < SEUIL_ALERTE)
        return false;

    if (nx < 0 || nx >= COLONNES || ny < 0 || ny >= LIGNES)
        return false;

    if (sim->grille[ny][nx].terrain == CASE_OBSTACLE)
        return false;

    if (sim->robot.batterie < COUT_DEPLACEMENT_ROBOT)
        return false;

    sim->robot.pos.x = nx;
    sim->robot.pos.y = ny;

    consommer_batterie_robot(sim, COUT_DEPLACEMENT_ROBOT);

    ramasser_dechet_robot(sim);
    deposer_dechets_centre(sim);

    return true;
}

void detecter_dechets_autour_drone(Simulation *sim)
{
    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            int x = sim->drone.pos.x + dx;
            int y = sim->drone.pos.y + dy;

            if (x < 0 || x >= COLONNES || y < 0 || y >= LIGNES)
                continue;

            if (sim->grille[y][x].etat_dechet == DECHET_CACHE &&
                sim->drone.batterie >= COUT_DETECTION_DRONE) {
                sim->grille[y][x].etat_dechet = DECHET_DETECTE;
                sim->stats.dechets_detectes++;

                consommer_batterie_drone(sim, COUT_DETECTION_DRONE);
            }
        }
    }
}

void generer_dechet_aleatoire(Simulation *sim)
{
    for (int essai = 0; essai < 50; essai++) {
        int x = rand() % COLONNES;
        int y = rand() % LIGNES;

        bool occupe =
            (x == sim->drone.pos.x && y == sim->drone.pos.y) ||
            (x == sim->robot.pos.x && y == sim->robot.pos.y);

        if (!occupe &&
            sim->grille[y][x].terrain == CASE_LIBRE &&
            sim->grille[y][x].etat_dechet == DECHET_AUCUN) {

            sim->grille[y][x].etat_dechet = DECHET_CACHE;
            sim->grille[y][x].type_dechet = (TypeDechet)(rand() % NB_TYPES_DECHETS);
            break;
        }
    }
}

bool ramasser_dechet_robot(Simulation *sim)
{
    int x = sim->robot.pos.x;
    int y = sim->robot.pos.y;

    if (sim->grille[y][x].etat_dechet == DECHET_DETECTE &&
        sim->robot.charge_actuelle < sim->robot.capacite_max &&
        sim->robot.batterie >= COUT_COLLECTE_ROBOT) {

        TypeDechet type = sim->grille[y][x].type_dechet;    

        sim->grille[y][x].etat_dechet = DECHET_AUCUN;
        sim->robot.charge_actuelle++;
        sim->stats.dechets_collectes++;

        switch (type) {
        case VERRE:
            sim->stats.verre_collecte++;
            break;

        case PLASTIQUE:
            sim->stats.plastique_collecte++;
            break;

        case METAL:
            sim->stats.metal_collecte++;
            break;

        case PAPIER:
            sim->stats.papier_collecte++;
            break;
    }

    sim->stats.score += calculer_points_dechet(type);

        consommer_batterie_robot(sim, COUT_COLLECTE_ROBOT);
        return true;
    }

    return false;
}

bool deposer_dechets_centre(Simulation *sim)
{
    int x = sim->robot.pos.x;
    int y = sim->robot.pos.y;

    if (sim->grille[y][x].terrain == CASE_CENTRE_COLLECTE &&
        sim->robot.charge_actuelle > 0) {

        sim->robot.charge_actuelle = 0;
        return true;
    }

    return false;
}

int calculer_points_dechet(TypeDechet type)
{
    switch (type) {
        case PLASTIQUE: return 15;
        case PAPIER:    return 10;
        case METAL:     return 25;
        case VERRE:     return 20;
        default:        return 5;
    }
}

/* Recharge de 1 % par cycle (100 ms) lorsque l'appareil est sur la station. */
static void gerer_recharge(Simulation *sim)
{
    if (sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain == CASE_STATION_RECHARGE) {
        sim->drone.batterie =
            limiter_batterie(sim->drone.batterie + 2, sim->drone.batterie_max);
    }

    if (sim->grille[sim->robot.pos.y][sim->robot.pos.x].terrain == CASE_STATION_RECHARGE) {
        sim->robot.batterie =
            limiter_batterie(sim->robot.batterie + 2, sim->robot.batterie_max);
    }
}

/* Retour automatique vers la station dès que l'autonomie devient juste. */
static void gerer_retour_station(Simulation *sim)
{
    int dx, dy;

    if (sim->drone.batterie > 0 &&
        doit_retourner_station(sim, sim->drone.pos,
                               sim->drone.batterie, COUT_DEPLACEMENT_DRONE)) {

        if (calculer_pas_et_distance_station(sim, sim->drone.pos, &dx, &dy) > 0 &&
            sim->drone.batterie >= COUT_DEPLACEMENT_DRONE) {

            sim->drone.pos.x += dx;
            sim->drone.pos.y += dy;
            consommer_batterie_drone(sim, COUT_DEPLACEMENT_DRONE);
        }
    }

    if (sim->robot.batterie > 0 &&
        doit_retourner_station(sim, sim->robot.pos,
                               sim->robot.batterie, COUT_DEPLACEMENT_ROBOT)) {

        if (calculer_pas_et_distance_station(sim, sim->robot.pos, &dx, &dy) > 0 &&
            sim->robot.batterie >= COUT_DEPLACEMENT_ROBOT) {

            sim->robot.pos.x += dx;
            sim->robot.pos.y += dy;
            consommer_batterie_robot(sim, COUT_DEPLACEMENT_ROBOT);
        }
    }
}

void gerer_extensions(Simulation *sim)
{
    gerer_recharge(sim);
    gerer_retour_station(sim);
}

void mettre_a_jour_simulation(Simulation *sim)
{
    sim->tour_actuel++;

    if (sim->tour_actuel % 30 == 0) {
        generer_dechet_aleatoire(sim);
    }

    gerer_extensions(sim);
}