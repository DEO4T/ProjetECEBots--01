#include <stdlib.h>
#include <time.h>
#include "simulation.h"

/*
 * La simulation ne fait aucun affichage.
 * Les informations sont accessibles dans la structure Simulation.
 */

#define BATTERIE_MAX 100
#define SEUIL_ALERTE 30
#define SEUIL_RETOUR 15

#define COUT_DEPLACEMENT_DRONE 2
#define COUT_DETECTION_DRONE 1
#define COUT_DEPLACEMENT_ROBOT 1
#define COUT_COLLECTE_ROBOT 2

/* Les temporisations sont conservees ici car types.h ne contient
   pas de champ "dernier_tic_recharge_ms". */
static unsigned long long dernier_tic_drone = 0;
static unsigned long long dernier_tic_robot = 0;

static unsigned long long temps_ms(void)
{
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);

    return (unsigned long long)ts.tv_sec * 1000ULL
         + (unsigned long long)ts.tv_nsec / 1000000ULL;
}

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

/* Recherche le premier pas d'un plus court chemin vers la station. */
static bool prochain_pas_station(const Simulation *sim,
                                 Position depart, int *dx, int *dy)
{
    int visite[LIGNES][COLONNES] = {{0}};
    Position precedent[LIGNES][COLONNES];
    Position file[LIGNES * COLONNES];

    int debut = 0;
    int fin = 0;

    const int directions[4][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1}
    };

    Position cible = {COLONNES - 1, LIGNES - 1};

    if (depart.x == cible.x && depart.y == cible.y) {
        *dx = 0;
        *dy = 0;
        return true;
    }

    file[fin++] = depart;
    visite[depart.y][depart.x] = 1;

    while (debut < fin) {
        Position p = file[debut++];

        for (int i = 0; i < 4; i++) {
            int nx = p.x + directions[i][0];
            int ny = p.y + directions[i][1];

            if (nx < 0 || nx >= COLONNES ||
                ny < 0 || ny >= LIGNES)
                continue;

            if (visite[ny][nx] ||
                sim->grille[ny][nx].terrain == CASE_OBSTACLE)
                continue;

            Position suivant = {nx, ny};
            precedent[ny][nx] = p;
            visite[ny][nx] = 1;

            if (nx == cible.x && ny == cible.y) {
                Position cur = cible;

                while (!(precedent[cur.y][cur.x].x == depart.x &&
                         precedent[cur.y][cur.x].y == depart.y)) {
                    cur = precedent[cur.y][cur.x];
                }

                *dx = cur.x - depart.x;
                *dy = cur.y - depart.y;
                return true;
            }

            file[fin++] = suivant;
        }
    }

    return false;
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
    sim->robot.capacite_max = 3;
    sim->robot.batterie_max = BATTERIE_MAX;
    sim->robot.batterie = BATTERIE_MAX;

    dernier_tic_drone = temps_ms();
    dernier_tic_robot = dernier_tic_drone;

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
    sim->grille[LIGNES - 1][COLONNES - 1].terrain =
        CASE_STATION_RECHARGE;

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

    if (sim->drone.batterie <= SEUIL_RETOUR)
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

    if (sim->robot.batterie <= SEUIL_RETOUR)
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

            if (sim->grille[y][x].etat_dechet == DECHET_CACHE) {
                sim->grille[y][x].etat_dechet = DECHET_DETECTE;
                sim->stats.dechets_detectes++;

                consommer_batterie_drone(sim,
                                         COUT_DETECTION_DRONE);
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
            sim->grille[y][x].type_dechet =
                (TypeDechet)(rand() % 3);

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

        sim->grille[y][x].etat_dechet = DECHET_AUCUN;
        sim->robot.charge_actuelle++;

        sim->stats.dechets_collectes++;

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

/* Recharge de 1 % toutes les 100 ms lorsque l'appareil est sur la station. */
static void gerer_recharge(Simulation *sim)
{
    unsigned long long maintenant = temps_ms();

    bool drone_station =
        sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain
        == CASE_STATION_RECHARGE;

    bool robot_station =
        sim->grille[sim->robot.pos.y][sim->robot.pos.x].terrain
        == CASE_STATION_RECHARGE;

    if (drone_station) {
        unsigned long long intervalles =
            (maintenant - dernier_tic_drone) / 100ULL;

        if (intervalles > 0) {
            sim->drone.batterie =
                limiter_batterie(sim->drone.batterie +
                                 (int)intervalles,
                                 sim->drone.batterie_max);

            dernier_tic_drone += intervalles * 100ULL;
        }
    } else {
        dernier_tic_drone = maintenant;
    }

    if (robot_station) {
        unsigned long long intervalles =
            (maintenant - dernier_tic_robot) / 100ULL;

        if (intervalles > 0) {
            sim->robot.batterie =
                limiter_batterie(sim->robot.batterie +
                                 (int)intervalles,
                                 sim->robot.batterie_max);

            dernier_tic_robot += intervalles * 100ULL;
        }
    } else {
        dernier_tic_robot = maintenant;
    }
}

/* Retour automatique quand la batterie atteint le seuil critique. */
static void gerer_retour_station(Simulation *sim)
{
    int dx, dy;

    if (sim->drone.batterie <= SEUIL_RETOUR &&
        sim->drone.batterie > 0 &&
        sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain
            != CASE_STATION_RECHARGE) {

        if (prochain_pas_station(sim, sim->drone.pos, &dx, &dy) &&
            sim->drone.batterie >= COUT_DEPLACEMENT_DRONE) {

            sim->drone.pos.x += dx;
            sim->drone.pos.y += dy;
            consommer_batterie_drone(sim,
                                     COUT_DEPLACEMENT_DRONE);
        }
    }

    if (sim->robot.batterie <= SEUIL_RETOUR &&
        sim->robot.batterie > 0 &&
        sim->grille[sim->robot.pos.y][sim->robot.pos.x].terrain
            != CASE_STATION_RECHARGE) {

        if (prochain_pas_station(sim, sim->robot.pos, &dx, &dy) &&
            sim->robot.batterie >= COUT_DEPLACEMENT_ROBOT) {

            sim->robot.pos.x += dx;
            sim->robot.pos.y += dy;
            consommer_batterie_robot(sim,
                                     COUT_DEPLACEMENT_ROBOT);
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
