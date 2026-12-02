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
#define LEGENDE_Y (ORIGINE_Y + 17)           /* ligne du haut de la legende    */

/* Pourcentage de batterie sous lequel on affiche la valeur en rouge. */
#define SEUIL_BATTERIE_FAIBLE 30

/* Codes renvoyes par getch() */
#define TOUCHE_ECHAP     27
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

/*
 * Choisit le symbole et la couleur de la case (x, y).
 * Ordre de priorite : drone > robot > dechet detecte > terrain.
 * Un dechet CACHE n'est pas affiche : la case ressemble a une case libre.
 */
static void choisir_symbole(const Simulation *sim, int x, int y,
                            char *symbole, int *couleur)
{
    const Case *c = &sim->grille[y][x];   /* attention : grille[ligne][colonne] */

    if (sim->drone.pos.x == x && sim->drone.pos.y == y) {
        *symbole = 'D'; *couleur = LIGHTCYAN;
    } else if (sim->robot.pos.x == x && sim->robot.pos.y == y) {
        *symbole = 'R'; *couleur = YELLOW;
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

/* Affiche une ligne "Batterie : xxx/xxx", en rouge si elle est faible. */
static void afficher_batterie(int x, int y, const char *nom, int batterie, int batterie_max, bool sur_station)
{
     int largeur = 10;  // Largeur de la barre en caractères
    int remplissage = 0;

    // Calcul du nombre de caractères remplis
    if (batterie_max > 0) {
        remplissage = batterie * largeur / batterie_max;
    }

    gotoxy(x, y);
    text_color(WHITE);
    printf("%-6s batterie : ", nom);

    if (batterie * 100 < SEUIL_BATTERIE_FAIBLE * batterie_max)
        text_color(LIGHTRED);
    else
        text_color(LIGHTGREEN);

    /* %3d : largeur fixe, pour que "100" remplace bien "99" sans laisser de chiffre */
    printf("%3d/%3d", batterie, batterie_max);

     // Affichage de la barre de batterie
     text_color(WHITE);
    printf(" [");

    for (int i = 0; i < largeur; i++) {
        if (i < remplissage){
            printf("#");
        } else {
            printf("-");
        }
    }
   
    printf("] %3d%%", batterie);
    // Affichage de l'indication de recharge si sur station et batterie pas pleine
    if (sur_station && batterie < batterie_max) {
        text_color(LIGHTCYAN);
        printf(" RECHARGE");
    }
    

    
}
/* ---------- Fonctions publiques (declarees dans affichage.h) ---------- */

void init_affichage(void)
{
    /* Agrandit la fenetre pour que grille + panneau tiennent sans defilement. */
    system("mode con: cols=110 lines=38");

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

            /* Redessin partiel : on ne touche a l'ecran que si la case a change */
            if (symbole != symbole_affiche[y][x] || couleur != couleur_affichee[y][x]) {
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

    gotoxy(PANNEAU_X, y++); text_color(WHITE);        printf("LEGENDE");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTCYAN);    printf("D"); text_color(LIGHTGRAY); printf("  drone");
    gotoxy(PANNEAU_X, y++); text_color(YELLOW);       printf("R"); text_color(LIGHTGRAY); printf("  robot");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTRED);     printf("*"); text_color(LIGHTGRAY); printf("  dechet detecte");
    gotoxy(PANNEAU_X, y++); text_color(BROWN);        printf("#"); text_color(LIGHTGRAY); printf("  obstacle");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTGREEN);   printf("C"); text_color(LIGHTGRAY); printf("  centre de collecte");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTMAGENTA); printf("S"); text_color(LIGHTGRAY); printf("  station de recharge");
    gotoxy(PANNEAU_X, y++); text_color(GREEN);        printf("."); text_color(LIGHTGRAY); printf("  case libre");

    y++;
    gotoxy(PANNEAU_X, y++); text_color(WHITE);     printf("TOUCHES");
    gotoxy(PANNEAU_X, y++); text_color(LIGHTGRAY); printf("Z Q S D : drone");
    gotoxy(PANNEAU_X, y++);                        printf("Fleches : robot");
    gotoxy(PANNEAU_X, y++);                        printf("Echap   : quitter");
}

void afficher_statistiques(const Simulation *sim)
{
    int y = STATS_Y;

    gotoxy(PANNEAU_X, y++); text_color(WHITE); printf("ECOBOTS");
    gotoxy(PANNEAU_X, y++); printf("Tour : %6d", sim->tour_actuel);
    y++;

    gotoxy(PANNEAU_X, y++); text_color(WHITE);
    printf("Robot  charge   : %d/%d", sim->robot.charge_actuelle, sim->robot.capacite_max);
    afficher_batterie(
    PANNEAU_X, y++, "Robot",
    sim->robot.batterie,
    sim->robot.batterie_max,
    sim->grille[sim->robot.pos.y][sim->robot.pos.x].terrain
        == CASE_STATION_RECHARGE
    );
    afficher_batterie(
    PANNEAU_X, y++, "Drone",
    sim->drone.batterie,
    sim->drone.batterie_max,
    sim->grille[sim->drone.pos.y][sim->drone.pos.x].terrain
        == CASE_STATION_RECHARGE
    );
    y++;

    gotoxy(PANNEAU_X, y++); text_color(WHITE);
    printf("DETAIL DES COLLECTES");

    text_color(WHITE);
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

    /* "while" et non "if" : on traite toutes les touches appuyees pendant le tour */
    while (kbhit()) {
        touche = getch();

        if (touche == PREFIXE_FLECHE_1 || touche == PREFIXE_FLECHE_2) {
            fleche = getch();   /* le vrai code de la fleche arrive au 2e getch() */
            switch (fleche) {
                case FLECHE_HAUT:   deplacer_robot(sim,  0, -1); break;  /* y augmente vers le bas */
                case FLECHE_BAS:    deplacer_robot(sim,  0,  1); break;
                case FLECHE_GAUCHE: deplacer_robot(sim, -1,  0); break;
                case FLECHE_DROITE: deplacer_robot(sim,  1,  0); break;
                default: break;
            }
        } else {
            switch (touche) {
                case 'z': case 'Z': deplacer_drone(sim,  0, -1); break;
                case 's': case 'S': deplacer_drone(sim,  0,  1); break;
                case 'q': case 'Q': deplacer_drone(sim, -1,  0); break;
                case 'd': case 'D': deplacer_drone(sim,  1,  0); break;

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
    }
}