#include <stdlib.h>
#include "simulation.h"

/*
 * La simulation ne fait aucun affichage.
 * Les informations sont accessibles dans la structure Simulation.
 */

#define BATTERIE_MAX 1000
#define SEUIL_ALERTE 300
#define SEUIL_RETOUR_MIN 100
#define MARGE_SECURITE_RETOUR 50
#define COUT_DEPLACEMENT_DRONE 3
#define COUT_DETECTION_DRONE 3
#define COUT_DEPLACEMENT_ROBOT 3
#define COUT_COLLECTE_ROBOT 3
#define GAIN_RECHARGE 50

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

static void consommer_batterie_robot(Simulation *sim, int id_robot, int cout)
{
    sim->robots[id_robot].batterie =
        limiter_batterie(sim->robots[id_robot].batterie - cout,
                         sim->robots[id_robot].batterie_max);
}

static void recharger_drone_si_sur_station(Simulation *sim)
{
    if (sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain == CASE_STATION_RECHARGE) {
        sim->drone.batterie =
            limiter_batterie(sim->drone.batterie + GAIN_RECHARGE, sim->drone.batterie_max);
    }
}

static void recharger_robot_si_sur_station(Simulation *sim, int id_robot)
{
    if (sim->grille[sim->robots[id_robot].pos.y][sim->robots[id_robot].pos.x].terrain == CASE_STATION_RECHARGE) {
        sim->robots[id_robot].batterie =
            limiter_batterie(sim->robots[id_robot].batterie + GAIN_RECHARGE, sim->robots[id_robot].batterie_max);
    }
}

/* Vérifie si un autre robot occupe déjà la case cible (hors centre et station). */
static bool case_occupee_par_autre_robot(const Simulation *sim, int id_robot, int x, int y)
{
    int terrain = sim->grille[y][x].terrain;
    if (terrain == CASE_CENTRE_COLLECTE || terrain == CASE_STATION_RECHARGE) {
        return false;
    }

    for (int i = 0; i < NB_ROBOTS; i++) {
        if (i != id_robot &&
            sim->robots[i].pos.x == x &&
            sim->robots[i].pos.y == y) {
            return true;
        }
    }
    return false;
}

/*
 * Calcule via BFS le premier pas (dx, dy) et la distance en cases
 * jusqu'à la station de recharge (retourne -1 si inaccessible).
 */
static int calculer_pas_bfs(const Simulation *sim,
                                            Position depart, Position cible,
                                            bool eviter_robots, int id_robot,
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

            if (eviter_robots && case_occupee_par_autre_robot(sim, id_robot, nx, ny))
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

static Position trouver_position_terrain(const Simulation *sim, int type_terrain)
{
    for (int y = 0; y < LIGNES; y++) {
        for (int x = 0; x < COLONNES; x++) {
            if (sim->grille[y][x].terrain == type_terrain) {
                Position p = {x, y};
                return p;
            }
        }
    }
    Position defaut = {0, 0};
    return defaut;
}

/* Indique si l'engin doit rentrer immédiatement à la station. */
static bool doit_retourner_station(const Simulation *sim,
                                   Position pos, int batterie, int cout_dep)
{
    if (sim->grille[pos.y][pos.x].terrain == CASE_STATION_RECHARGE) {
        return false;
    }

    int dx, dy;  
    Position station = trouver_position_terrain(sim, CASE_STATION_RECHARGE);
    int dist = calculer_pas_bfs(sim, pos, station, false, -1, &dx, &dy);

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
    sim->mode_automatique = false; // Démarre en mode manuel
    sim->robot_actif = 0;

    sim->drone.pos.x = 1;
    sim->drone.pos.y = 1;
    sim->drone.batterie_max = BATTERIE_MAX;
    sim->drone.batterie = BATTERIE_MAX;

    for (int i = 0; i < NB_ROBOTS; i++) {
        sim->robots[i].pos.x = 2 + i;
        sim->robots[i].pos.y = 2;
        sim->robots[i].charge_actuelle = 0;
        sim->robots[i].capacite_max = CAPACITE_MAX_ROBOT;
        sim->robots[i].batterie_max = BATTERIE_MAX;
        sim->robots[i].batterie = BATTERIE_MAX;
        sim->robots[i].cible.x = -1;
        sim->robots[i].cible.y = -1;
        sim->robots[i].a_une_cible = false;
    }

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

/* Tire aléatoirement une case située uniquement sur les bords de la grille. */
static Position tirer_case_bord(void)
{
    Position p;
    int cote = rand() % 4;

    switch (cote) {
        case 0:  p.x = rand() % COLONNES; p.y = 0;          break; // Bord haut
        case 1:  p.x = rand() % COLONNES; p.y = LIGNES - 1; break; // Bord bas
        case 2:  p.x = 0;                 p.y = rand() % LIGNES; break; // Bord gauche
        default: p.x = COLONNES - 1;      p.y = rand() % LIGNES; break; // Bord droit
    }
    return p;
}

/* Vérifie qu'un rectangle [x0..x0+larg-1] x [y0..y0+haut-1] et sa marge de 1 case sont libres. */
static bool zone_obstacle_valide(const Simulation *sim, int x0, int y0, int larg, int haut)
{
    if (x0 < 0 || y0 < 0 || x0 + larg > COLONNES || y0 + haut > LIGNES) {
        return false;
    }

    int x_min = (x0 > 0) ? x0 - 1 : 0;
    int y_min = (y0 > 0) ? y0 - 1 : 0;
    int x_max = (x0 + larg < COLONNES) ? x0 + larg : COLONNES - 1;
    int y_max = (y0 + haut < LIGNES)   ? y0 + haut : LIGNES - 1;

    for (int y = y_min; y <= y_max; y++) {
        for (int x = x_min; x <= x_max; x++) {
            /* 1. Aucune case (ni marge) ne doit contenir un obstacle, C ou S */
            if (sim->grille[y][x].terrain != CASE_LIBRE) {
                return false;
            }

            /* 2. Protéger la zone de départ du drone (1, 1) et des robots (2..2+NB_ROBOTS-1, 2) */
            if (x == sim->drone.pos.x && y == sim->drone.pos.y) {
                return false;
            }
            for (int i = 0; i < NB_ROBOTS; i++) {
                if (x == sim->robots[i].pos.x && y == sim->robots[i].pos.y) {
                    return false;
                }
            }
        }
    }

    return true;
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

    /* 1. Placement aléatoire de C et S sur les contours (distance de Manhattan >= 15) */
    Position pos_c = tirer_case_bord();
    Position pos_s;
    do {
        pos_s = tirer_case_bord();
    } while ((abs(pos_c.x - pos_s.x) + abs(pos_c.y - pos_s.y)) < 15);

    sim->grille[pos_c.y][pos_c.x].terrain = CASE_CENTRE_COLLECTE;
    sim->grille[pos_s.y][pos_s.x].terrain = CASE_STATION_RECHARGE;

    /* 2. Génération de 6 à 8 groupes d'obstacles (lignes H, lignes V, blocs) */
    int nb_groupes = 6 + (rand() % 3); // 6, 7 ou 8 groupes

    for (int g = 0; g < nb_groupes; g++) {
        int forme = rand() % 3;
        int larg = 1, haut = 1;

        if (forme == 0) {
            larg = 3 + (rand() % 4); // Ligne horizontale : 3 à 6 x 1
            haut = 1;
        } else if (forme == 1) {
            larg = 1;                // Ligne verticale : 1 x 3 à 6
            haut = 3 + (rand() % 4);
        } else {
            larg = 2 + (rand() % 2); // Bloc compact : 2 à 3 x 2 à 3
            haut = 2 + (rand() % 2);
        }

        for (int essai = 0; essai < 50; essai++) {
            int x0 = rand() % (COLONNES - larg + 1);
            int y0 = rand() % (LIGNES - haut + 1);

            if (zone_obstacle_valide(sim, x0, y0, larg, haut)) {
                for (int dy = 0; dy < haut; dy++) {
                    for (int dx = 0; dx < larg; dx++) {
                        sim->grille[y0 + dy][x0 + dx].terrain = CASE_OBSTACLE;
                    }
                }
                break;
            }
        }
    }
}


void basculer_mode_simulation(Simulation *sim)
{
    sim->mode_automatique = !sim->mode_automatique;

    // Réinitialise les cibles assignées lors d'un changement de mode
    for (int i = 0; i < NB_ROBOTS; i++) {
        sim->robots[i].a_une_cible = false;
    }
}

bool deplacer_drone(Simulation *sim, int dx, int dy)
{
    int nx = sim->drone.pos.x + dx;
    int ny = sim->drone.pos.y + dy;

    /* Bloque le pilotage si retour auto actif ou recharge en cours */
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
    recharger_drone_si_sur_station(sim);

    return true;
}

bool deplacer_robot(Simulation *sim, int id_robot, int dx, int dy)
{
    if (id_robot < 0 || id_robot >= NB_ROBOTS)
        return false;

    Robot *r = &sim->robots[id_robot];
    int nx = r->pos.x + dx;
    int ny = r->pos.y + dy;

    /* Bloque le pilotage si retour auto actif ou recharge en cours */
    if (doit_retourner_station(sim, r->pos,
                               r->batterie, COUT_DEPLACEMENT_ROBOT))
        return false;

    if (sim->grille[r->pos.y][r->pos.x].terrain == CASE_STATION_RECHARGE &&
        r->batterie < SEUIL_ALERTE)
        return false;

    if (nx < 0 || nx >= COLONNES || ny < 0 || ny >= LIGNES)
        return false;

    if (sim->grille[ny][nx].terrain == CASE_OBSTACLE)
        return false;

    if (case_occupee_par_autre_robot(sim, id_robot, nx, ny))
        return false;

    if (r->batterie < COUT_DEPLACEMENT_ROBOT)
        return false;

    r->pos.x = nx;
    r->pos.y = ny;

    consommer_batterie_robot(sim, id_robot, COUT_DEPLACEMENT_ROBOT);

    ramasser_dechet_robot(sim, id_robot);
    deposer_dechets_centre(sim, id_robot);
    recharger_robot_si_sur_station(sim, id_robot);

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

        bool occupe = (x == sim->drone.pos.x && y == sim->drone.pos.y);
        for (int i = 0; i < NB_ROBOTS && !occupe; i++) {
            if (x == sim->robots[i].pos.x && y == sim->robots[i].pos.y) {
                occupe = true;
            }
        }

        if (!occupe &&
            sim->grille[y][x].terrain == CASE_LIBRE &&
            sim->grille[y][x].etat_dechet == DECHET_AUCUN) {

            sim->grille[y][x].etat_dechet = DECHET_CACHE;
            sim->grille[y][x].type_dechet = (TypeDechet)(rand() % NB_TYPES_DECHETS);
            break;
        }
    }
}

bool ramasser_dechet_robot(Simulation *sim, int id_robot)
{
    if (id_robot < 0 || id_robot >= NB_ROBOTS)
        return false;

    Robot *r = &sim->robots[id_robot];
    int x = r->pos.x;
    int y = r->pos.y;

    if (sim->grille[y][x].etat_dechet == DECHET_DETECTE &&
        r->charge_actuelle < r->capacite_max &&
        r->batterie >= COUT_COLLECTE_ROBOT) {

        TypeDechet type = sim->grille[y][x].type_dechet;

        sim->grille[y][x].etat_dechet = DECHET_AUCUN;
        r->inventaire[r->charge_actuelle] = type;
        r->charge_actuelle++;
        r->a_une_cible = false;
        sim->stats.dechets_collectes++;

        switch (type) {
            case VERRE:     sim->stats.verre_collecte++;     break;
            case PLASTIQUE: sim->stats.plastique_collecte++; break;
            case METAL:     sim->stats.metal_collecte++;     break;
            case PAPIER:    sim->stats.papier_collecte++;    break;
        }

        sim->stats.score += calculer_points_dechet(type);
        consommer_batterie_robot(sim, id_robot, COUT_COLLECTE_ROBOT);
        return true;
    }

    return false;
}

bool deposer_dechets_centre(Simulation *sim, int id_robot)
{
    if (id_robot < 0 || id_robot >= NB_ROBOTS)
        return false;

    Robot *r = &sim->robots[id_robot];
    int x = r->pos.x;
    int y = r->pos.y;

    if (sim->grille[y][x].terrain == CASE_CENTRE_COLLECTE &&
        r->charge_actuelle > 0) {

        r->charge_actuelle = 0;
        r->a_une_cible = false;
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

/* Recharge de GAIN_RECHARGE par cycle (100 ms) lorsque l'appareil est sur la station. */
static void gerer_recharge(Simulation *sim)
{
    recharger_drone_si_sur_station(sim);

    for (int i = 0; i < NB_ROBOTS; i++) {
        recharger_robot_si_sur_station(sim, i);
    }
}

/* Retour automatique vers la station dès que l'autonomie devient juste. */
static void gerer_retour_station(Simulation *sim)
{
    int dx, dy;

    if (sim->drone.batterie > 0 &&
        doit_retourner_station(sim, sim->drone.pos,
                               sim->drone.batterie, COUT_DEPLACEMENT_DRONE)) {

        Position station = trouver_position_terrain(sim, CASE_STATION_RECHARGE);
        if (calculer_pas_bfs(sim, sim->drone.pos, station, false, -1, &dx, &dy) > 0 &&
            sim->drone.batterie >= COUT_DEPLACEMENT_DRONE) {

            sim->drone.pos.x += dx;
            sim->drone.pos.y += dy;
            consommer_batterie_drone(sim, COUT_DEPLACEMENT_DRONE);
            recharger_drone_si_sur_station(sim);
        }
    }

    for (int i = 0; i < NB_ROBOTS; i++) {
        if (sim->robots[i].batterie > 0 &&
            doit_retourner_station(sim, sim->robots[i].pos,
                                   sim->robots[i].batterie, COUT_DEPLACEMENT_ROBOT)) {

            Position station = trouver_position_terrain(sim, CASE_STATION_RECHARGE);
            int dist = calculer_pas_bfs(sim, sim->robots[i].pos, station, true, i, &dx, &dy);
            if (dist < 0) {
                dist = calculer_pas_bfs(sim, sim->robots[i].pos, station, false, -1, &dx, &dy);
            }
            if (dist > 0 &&
                sim->robots[i].batterie >= COUT_DEPLACEMENT_ROBOT &&
                !case_occupee_par_autre_robot(sim, i, sim->robots[i].pos.x + dx, sim->robots[i].pos.y + dy)) {

                sim->robots[i].pos.x += dx;
                sim->robots[i].pos.y += dy;
                consommer_batterie_robot(sim, i, COUT_DEPLACEMENT_ROBOT);
                recharger_robot_si_sur_station(sim, i);
            }
        }
    }
}

static bool dechet_deja_cible_par_autre_robot(const Simulation *sim, int id_robot, int x, int y)
{
    for (int i = 0; i < NB_ROBOTS; i++) {
        if (i == id_robot) continue;
        if (sim->robots[i].a_une_cible &&
            sim->robots[i].cible.x == x &&
            sim->robots[i].cible.y == y) {
            return true;
        }
    }
    return false;
}

static bool trouver_dechet_plus_proche(const Simulation *sim, int id_robot, Position *meilleur_dechet)
{
    int dist_min = LIGNES * COLONNES + 1;
    bool trouve = false;
    int dx, dy;

    for (int y = 0; y < LIGNES; y++) {
        for (int x = 0; x < COLONNES; x++) {
            if (sim->grille[y][x].etat_dechet == DECHET_DETECTE &&
                !dechet_deja_cible_par_autre_robot(sim, id_robot, x, y)) {

                Position candidat = {x, y};
                int dist = calculer_pas_bfs(sim, sim->robots[id_robot].pos, candidat, false, -1, &dx, &dy);
                if (dist >= 0 && dist < dist_min) {
                    dist_min = dist;
                    *meilleur_dechet = candidat;
                    trouve = true;
                }
            }
        }
    }

    return trouve;
}

static void patrouiller_drone_auto(Simulation *sim)
{
    static int dir_x = 1;
    static int dir_y = 1;

    if (doit_retourner_station(sim, sim->drone.pos,
                               sim->drone.batterie, COUT_DEPLACEMENT_DRONE)) {
        return;
    }

    if (!deplacer_drone(sim, dir_x, 0)) {
        dir_x = -dir_x;
        if (!deplacer_drone(sim, 0, dir_y)) {
            dir_y = -dir_y;
            deplacer_drone(sim, 0, dir_y);
        }
    }
}

void executer_tour_automatique(Simulation *sim)
{
    Position centre = trouver_position_terrain(sim, CASE_CENTRE_COLLECTE);

    patrouiller_drone_auto(sim);

    for (int i = 0; i < NB_ROBOTS; i++) {
        Robot *r = &sim->robots[i];

        if (doit_retourner_station(sim, r->pos, r->batterie, COUT_DEPLACEMENT_ROBOT)) {
            r->a_une_cible = false;
            continue;
        }

        if (r->a_une_cible &&
            !(r->cible.x == centre.x && r->cible.y == centre.y) &&
            sim->grille[r->cible.y][r->cible.x].etat_dechet != DECHET_DETECTE) {
            r->a_une_cible = false;
        }

        if (r->charge_actuelle >= r->capacite_max) {
            r->cible = centre;
            r->a_une_cible = true;
        } else {
            Position dechet;
            if (trouver_dechet_plus_proche(sim, i, &dechet)) {
                r->cible = dechet;
                r->a_une_cible = true;
            } else if (r->charge_actuelle > 0) {
                r->cible = centre;
                r->a_une_cible = true;
            } else {
                r->a_une_cible = false;
            }
        }

        if (r->a_une_cible) {
            int dx = 0, dy = 0;
            int dist = calculer_pas_bfs(sim, r->pos, r->cible, true, i, &dx, &dy);
            if (dist < 0) {
                dist = calculer_pas_bfs(sim, r->pos, r->cible, false, -1, &dx, &dy);
            }
            if (dist > 0) {
                deplacer_robot(sim, i, dx, dy);
            }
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

    if (sim->mode_automatique) {
        executer_tour_automatique(sim);
    }

    gerer_extensions(sim);
}