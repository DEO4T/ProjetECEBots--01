/*
 * affichage.c - Interface console et controles clavier  (Timothee)
 *
 * Ce module LIT la structure Simulation pour dessiner l'ecran, et transforme
 * les touches en appels aux fonctions de simulation.c.
 *
 * Version multi-robots :
 *  - chaque robot est affiche par son numero (1, 2, 3...) ;
 *  - en mode manuel, le robot pilote (sim->robot_actif) est en jaune ;
 *  - le panneau affiche le mode (MANUEL / AUTO) et l'etat de chaque robot ;
 *  - touches : Tab = robot suivant, M = changer de mode.
 */

#include <stdio.h>
#include <stdlib.h>
#include <conio.h>
#include "affichage.h"
#include "simulation.h"
#include "affichage_console.h"

/* ---------- Constantes de mise en page ---------- */

#define ORIGINE_X 0                          /* coin haut-gauche du cadre      */
#define ORIGINE_Y 0
#define LARGEUR_CADRE (2 * COLONNES + 1)     /* 65 caracteres entre les '|'   */
#define PANNEAU_X (ORIGINE_X + LARGEUR_CADRE + 5)   /* colonne du panneau droit */
#define STATS_Y   (ORIGINE_Y)                /* ligne du haut des statistiques */
#define TOUCHES_X (PANNEAU_X + 30)           /* colonne de droite : touches    */
#define TOUCHES_Y (STATS_Y + 10)             /* aligne avec DETAIL COLLECTES   */

/* La legende commence sous les statistiques, dont la hauteur depend du nombre
   de robots (2 lignes par robot). */
#define LEGENDE_Y (STATS_Y + 15 + 2 * NB_ROBOTS)

/* Pourcentage de batterie sous lequel on affiche la valeur en rouge. */
#define SEUIL_BATTERIE_FAIBLE 30

/* Couleurs des robots sur la grille */
#define COULEUR_ROBOT_ACTIF  YELLOW      /* robot pilote au clavier (mode manuel) */
#define COULEUR_ROBOT_AUTRE  LIGHTBLUE   /* les autres robots                     */

/* Codes renvoyes par getch() */
#define TOUCHE_ECHAP     27
#define TOUCHE_TAB       9
#define PREFIXE_FLECHE_1 0     /* une fleche envoie 2 codes : 0 ou 224, puis le code de la fleche */
#define PREFIXE_FLECHE_2 224
#define FLECHE_HAUT      72
#define FLECHE_BAS       80
#define FLECHE_GAUCHE    75
#define FLECHE_DROITE    77

/* ---------- Memoire de ce qui est deja affiche ----------
 * Pour eviter le scintillement, on ne redessine une case que si son symbole
 * ou sa couleur a change depuis le tour precedent.
 * Les tableaux "static" sont initialises a 0 : le symbole 0 n'est jamais
 * utilise, donc au premier tour toutes les cases sont dessinees.
 */
static char symbole_affiche[LIGNES][COLONNES];
static int  couleur_affichee[LIGNES][COLONNES];

/* Dessine le cadre autour de la grille. Il ne change jamais : dessine une seule fois. */
static void dessiner_cadre(void)
{
    int i, y;

    text_color(LIGHTGRAY);

    gotoxy(ORIGINE_X, ORIGINE_Y);
    printf("+");
    for (i = 0; i < LARGEUR_CADRE; i++) printf("-");
    printf("+");

    gotoxy(ORIGINE_X, ORIGINE_Y + LIGNES + 1);
    printf("+");
    for (i = 0; i < LARGEUR_CADRE; i++) printf("-");
    printf("+");

    for (y = 0; y < LIGNES; y++) {
        gotoxy(ORIGINE_X, ORIGINE_Y + 1 + y);
        printf("|");
        gotoxy(ORIGINE_X + LARGEUR_CADRE + 1, ORIGINE_Y + 1 + y);
        printf("|");
    }
}

/* Renvoie l'indice du robot present sur la case (x, y), ou -1 s'il n'y en a aucun. */
static int robot_sur_case(const Simulation *sim, int x, int y)
{
    int i;

    for (i = 0; i < NB_ROBOTS; i++) {
        if (sim->robots[i].pos.x == x && sim->robots[i].pos.y == y)
            return i;
    }
    return -1;
}

/*
 * Choisit le symbole et la couleur de la case (x, y).
 * Ordre de priorite : drone > robot > dechet detecte > terrain.
 * Un dechet CACHE n'est pas affiche : la case ressemble a une case libre.
 */
static void choisir_symbole(const Simulation *sim, int x, int y,
                            char *symbole, int *couleur)
{
    const Case *c = &sim->grille[y][x];   /* attention : grille[ligne][colonne] */
    int id = robot_sur_case(sim, x, y);

    if (sim->drone.pos.x == x && sim->drone.pos.y == y) {
        *symbole = 'D'; *couleur = LIGHTCYAN;
    } else if (id != -1) {
        *symbole = (char)('1' + id);      /* robot 0 -> '1', robot 1 -> '2', ... */
        if (!sim->mode_automatique && id == sim->robot_actif)
            *couleur = COULEUR_ROBOT_ACTIF;
        else
            *couleur = COULEUR_ROBOT_AUTRE;
    } else if (c->etat_dechet == DECHET_DETECTE) {
        *symbole = '*'; *couleur = LIGHTRED;
    } else if (c->terrain == CASE_OBSTACLE) {
        *symbole = '#'; *couleur = BROWN;
    } else if (c->terrain == CASE_CENTRE_COLLECTE) {
        *symbole = 'C'; *couleur = LIGHTGREEN;
    } else if (c->terrain == CASE_STATION_RECHARGE) {
        *symbole = 'S'; *couleur = LIGHTMAGENTA;
    } else {
        *symbole = '.'; *couleur = GREEN;   /* case libre (ou dechet encore cache) */
    }
}

/*
 * Affiche une ligne de batterie :  "<nom>  85% [########--] RECHARGE"
 * Le pourcentage est calcule a partir de batterie / batterie_max, ce qui marche
 * quelle que soit l'unite choisie dans simulation.c (100 ou 1000 par exemple).
 */
static void afficher_batterie(int x, int y, const char *nom,
                              int batterie, int batterie_max, bool sur_station)
{
    int largeur = 10;        /* largeur de la barre en caracteres */
    int pourcentage = 0;
    int remplissage, i;

    if (batterie_max > 0)
        pourcentage = batterie * 100 / batterie_max;
    remplissage = pourcentage * largeur / 100;

    gotoxy(x, y);
    text_color(WHITE);
    printf("%-10s", nom);

    if (pourcentage < SEUIL_BATTERIE_FAIBLE)
        text_color(LIGHTRED);
    else
        text_color(LIGHTGREEN);

    /* %3d : largeur fixe, pour que "100" remplace bien "99" sans laisser de chiffre */
    printf("%3d%% [", pourcentage);
    for (i = 0; i < largeur; i++)
        printf(i < remplissage ? "#" : "-");
    printf("]");

    /* "RECHARGE" si l'engin est sur la station et pas plein.
       Sinon on ecrit des espaces de la meme longueur, pour EFFACER un ancien
       "RECHARGE" reste a l'ecran (on n'efface jamais l'ecran avec clrscr). */
    if (sur_station && batterie < batterie_max) {
        text_color(LIGHTCYAN);
        printf(" RECHARGE");
    } else {
        printf("         ");
    }
}

/* Indique si la position pos est sur une station de recharge. */
static bool est_sur_station(const Simulation *sim, Position pos)
{
    return sim->grille[pos.y][pos.x].terrain == CASE_STATION_RECHARGE;
}

/* ---------- Fonctions publiques (declarees dans affichage.h) ---------- */

void init_affichage(void)
{
    HANDLE hOut = GetStdHandle(STD_OUTPUT_HANDLE);
    COORD taille = {120, 42};
    SMALL_RECT rect = {0, 0, 114, 39};

    SetConsoleScreenBufferSize(hOut, taille);
    SetConsoleWindowInfo(hOut, TRUE, &rect);

    clrscr();
    hide_cursor();
    dessiner_cadre();
}

void afficher_grille(const Simulation *sim)
{
    int x, y;
    char symbole;
    int couleur;

    for (y = 0; y < LIGNES; y++) {
        for (x = 0; x < COLONNES; x++) {
            choisir_symbole(sim, x, y, &symbole, &couleur);

            /* Redessin partiel : on redessine si la case a change, ou si S / C
               est libre afin de garantir leur reapparition des qu'un engin part. */
            if (symbole != symbole_affiche[y][x] || couleur != couleur_affichee[y][x] ||
                symbole == 'S' || symbole == 'C') {
                /* +1 pour le bord '|', +1 pour l'espace avant le symbole */
                gotoxy(ORIGINE_X + 2 + 2 * x, ORIGINE_Y + 1 + y);
                text_color(couleur);
                printf("%c", symbole);

                symbole_affiche[y][x] = symbole;
                couleur_affichee[y][x] = couleur;
            }
        }
    }
}

void afficher_legende(void)
{
    int y = LEGENDE_Y;
    int i;

    gotoxy(PANNEAU_X, y++); text_color(WHITE);        printf("LEGENDE");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTCYAN);    printf("D"); text_color(LIGHTGRAY); printf("    drone");

    /* Une ligne pour les robots : "1 2 3  robots (jaune = pilote)" */
    gotoxy(PANNEAU_X, y++);
    text_color(COULEUR_ROBOT_AUTRE);
    for (i = 0; i < NB_ROBOTS; i++) printf("%d ", i + 1);
    text_color(LIGHTGRAY); printf(" robots (");
    text_color(COULEUR_ROBOT_ACTIF); printf("jaune");
    text_color(LIGHTGRAY); printf(" = pilote)");

    gotoxy(PANNEAU_X, y++); text_color(LIGHTRED);     printf("*"); text_color(LIGHTGRAY); printf("    dechet detecte");
    gotoxy(PANNEAU_X, y++); text_color(BROWN);        printf("#"); text_color(LIGHTGRAY); printf("    obstacle");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTGREEN);   printf("C"); text_color(LIGHTGRAY); printf("    centre de collecte");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTMAGENTA); printf("S"); text_color(LIGHTGRAY); printf("    station de recharge");
    gotoxy(PANNEAU_X, y++); text_color(GREEN);        printf("."); text_color(LIGHTGRAY); printf("    case libre");

    /* Colonne de droite : touches (format compact sans depassement) */
    y = TOUCHES_Y;
    gotoxy(TOUCHES_X, y++); text_color(WHITE);     printf("TOUCHES");
    gotoxy(TOUCHES_X, y++); text_color(LIGHTGRAY); printf("ZQSD:drone");
    gotoxy(TOUCHES_X, y++);                        printf("^v<>:robot");
    gotoxy(TOUCHES_X, y++);                        printf("Tab:suivant");
    gotoxy(TOUCHES_X, y++);                        printf("M:manuel/auto");
    gotoxy(TOUCHES_X, y++);                        printf("Echap:quitter");
}

void afficher_statistiques(const Simulation *sim)
{
    int y = STATS_Y;
    int i;
    char nom[32];

    gotoxy(PANNEAU_X, y++); text_color(WHITE); printf("ECOBOTS");
    gotoxy(PANNEAU_X, y++); printf("Tour : %6d", sim->tour_actuel);

    /* Mode actuel. "AUTO  " a 2 espaces pour effacer la fin de "MANUEL". */
    gotoxy(PANNEAU_X, y++); text_color(WHITE); printf("Mode : ");
    if (sim->mode_automatique) {
        text_color(LIGHTMAGENTA); printf("AUTO  ");
    } else {
        text_color(LIGHTGREEN);   printf("MANUEL");
    }
    y++;

    /* Deux lignes par robot : charge, puis batterie */
    for (i = 0; i < NB_ROBOTS; i++) {
        const Robot *r = &sim->robots[i];
        bool pilote = !sim->mode_automatique && i == sim->robot_actif;

        gotoxy(PANNEAU_X, y++);
        text_color(pilote ? COULEUR_ROBOT_ACTIF : WHITE);
        /* '>' devant le robot pilote, un espace sinon (pour effacer l'ancien '>') */
        printf("%c Robot %d  charge : %d/%d", pilote ? '>' : ' ', i + 1,
               r->charge_actuelle, r->capacite_max);

        snprintf(nom, sizeof(nom), "  Robot %d", i + 1);
        afficher_batterie(PANNEAU_X, y++, nom, r->batterie, r->batterie_max,
                          est_sur_station(sim, r->pos));
    }

    afficher_batterie(PANNEAU_X, y++, "  Drone", sim->drone.batterie,
                      sim->drone.batterie_max, est_sur_station(sim, sim->drone.pos));
    y++;

    gotoxy(PANNEAU_X, y++); text_color(WHITE);
    printf("DETAIL DES COLLECTES");
    gotoxy(PANNEAU_X, y++); printf("Dechets detectes  : %4d", sim->stats.dechets_detectes);
    gotoxy(PANNEAU_X, y++); printf("Dechets collectes : %4d", sim->stats.dechets_collectes);

    text_color(LIGHTGRAY);
    gotoxy(PANNEAU_X, y++); printf("  verre     : %4d", sim->stats.verre_collecte);
    gotoxy(PANNEAU_X, y++); printf("  plastique : %4d", sim->stats.plastique_collecte);
    gotoxy(PANNEAU_X, y++); printf("  metal     : %4d", sim->stats.metal_collecte);
    gotoxy(PANNEAU_X, y++); printf("  papier    : %4d", sim->stats.papier_collecte);

    text_color(YELLOW);
    gotoxy(PANNEAU_X, y++); printf("Score : %6d", sim->stats.score);
}

void rafraichir_ecran(const Simulation *sim)
{
    /* Pas de clrscr() ici : effacer tout l'ecran a chaque tour ferait scintiller. */
    afficher_grille(sim);
    afficher_statistiques(sim);
    afficher_legende();
}

void traiter_entrees_clavier(Simulation *sim)
{
    int touche, fleche;
    int dx, dy;

    /* Une action par tour (100 ms) pour ne jamais traverser une case (comme S)
       sans que le tour de simulation et l'affichage ne s'executent dessus. */
    if (kbhit()) {
        touche = getch();

        if (touche == PREFIXE_FLECHE_1 || touche == PREFIXE_FLECHE_2) {
            fleche = getch();   /* le vrai code de la fleche arrive au 2e getch() */

            /* On traduit la fleche en direction (y augmente vers le bas) */
            dx = 0;
            dy = 0;
            switch (fleche) {
                case FLECHE_HAUT:   dy = -1; break;
                case FLECHE_BAS:    dy =  1; break;
                case FLECHE_GAUCHE: dx = -1; break;
                case FLECHE_DROITE: dx =  1; break;
                default: break;
            }

            /* En mode auto, le clavier ne pilote pas les robots */
            if (!sim->mode_automatique && (dx != 0 || dy != 0))
                deplacer_robot(sim, sim->robot_actif, dx, dy);
        } else {
            switch (touche) {
                /* Drone : seulement en mode manuel (en auto, il patrouille seul) */
                case 'z': case 'Z': if (!sim->mode_automatique) deplacer_drone(sim,  0, -1); break;
                case 's': case 'S': if (!sim->mode_automatique) deplacer_drone(sim,  0,  1); break;
                case 'q': case 'Q': if (!sim->mode_automatique) deplacer_drone(sim, -1,  0); break;
                case 'd': case 'D': if (!sim->mode_automatique) deplacer_drone(sim,  1,  0); break;

                /* Tab : robot suivant. Le modulo fait revenir au robot 0 apres le dernier. */
                case TOUCHE_TAB:
                    sim->robot_actif = (sim->robot_actif + 1) % NB_ROBOTS;
                    break;

                /* M : bascule manuel <-> auto (fonction de simulation.c) */
                case 'm': case 'M':
                    basculer_mode_simulation(sim);
                    break;

                case TOUCHE_ECHAP:
                    sim->en_cours = false;
                    gotoxy(0, ORIGINE_Y + LIGNES + 3);
                    text_color(LIGHTGRAY);
                    show_cursor();
                    printf("Simulation terminee au tour %d.\n", sim->tour_actuel);
                    return;

                default: break;
            }
        }

        /* Vide les repetitions clavier accumulees pendant le Sleep(100) */
        while (kbhit()) {
            getch();
        }
    }
}