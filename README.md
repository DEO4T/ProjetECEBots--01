<div align="center">

# 🌿 EcoBots — Surveillance & Nettoyage d'une Réserve Naturelle

**Projet Informatique 1 (ING1) — ECE Paris**  
*Simulation en langage C de détection et collecte autonome de déchets par drone et flotte de robots tout-terrain.*

</div>

---

## 📖 Présentation du projet

Dans une réserve naturelle fragile parsemée d'obstacles naturels (forêts denses, falaises, plans d'eau), l'intervention humaine est difficile. **EcoBots** simule le déploiement coordonné d'un **drone de surveillance aérien** et d'une **flotte de robots terrestres coopératifs** afin de repérer, collecter et recycler les déchets abandonnés dans la réserve.

### 🎯 Fonctionnalités principales

* **Terrain dynamique :** Grille rectangulaire comprenant zones libres, obstacles infranchissables, centres de collecte et stations de recharge.
* **Apparition aléatoire :** Génération continue de déchets cachés tout au long de la simulation.
* **Reconnaissance aérienne (Drone) :** Détection des déchets cachés dans un rayon de **8 cases voisines** autour du drone.
* **Flotte multi-robots coopérative :** Déploiement de plusieurs robots terrestres disposant des mêmes capacités (déplacement au sol, capacité de transport, batterie) qui se répartissent la collecte sans doublon de cible.
* **Mode Manuel & Mode Automatique :** Bascule à tout moment entre le pilotage manuel au clavier et un mode 100 % autonome piloté par un algorithme de plus court chemin (**BFS**).
* **Temps réel non bloquant :** Pilotage fluide via `<conio.h>` et affichage console optimisé sans scintillement (`affichage_console.h`).

---

## 🎮 Commandes en jeu

| Entité / Action | Touches | Description |
| :--- | :---: | :--- |
| **🚁 Drone de surveillance** | `Z` `Q` `S` `D` | Déplacement aérien (Haut, Gauche, Bas, Droite) et scan automatique des 8 cases adjacentes *(mode manuel)*. |
| **🤖 Robot de collecte** | `↑` `←` `↓` `→` | Déplacement au sol du robot sélectionné, ramassage des déchets détectés et dépôt au centre *(mode manuel)*. |
| **🔄 Changer de robot** | `Tab` | Permet de basculer le contrôle manuel d'un robot à l'autre. |
| **⚙️ Changer de mode** | `M` | Bascule en temps réel entre le **Mode Manuel** et le **Mode Automatique**. |
| **🚪 Quitter** | `Échap` (`ESC`) | Arrête proprement la simulation. |

---

## 🏗️ Architecture du projet

Le code respecte une **séparation stricte entre le moteur de simulation (logique pure) et l'IHM (affichage et entrées clavier)** :

```text
EcoBots/
├── README.md                  # Présentation et documentation du dépôt
├── .gitignore                 # Exclusions Git (*.exe, *.o, bin/, obj/)
├── include/                   # Fichiers d'en-tête (.h)
│   ├── types.h                # Structures de données (Grille, Drone, Robot, Stats, Simulation)
│   ├── simulation.h           # Prototypes du moteur de simulation
│   ├── affichage.h            # Prototypes de l'interface console et du clavier
│   └── affichage_console.h    # Bibliothèque console fournie (gotoxy, text_color, etc.)
└── src/                       # Fichiers sources (.c)
    ├── main.c                 # Boucle principale et synchronisation
    ├── simulation.c           # Règles métier, autonomie BFS et extensions (sans printf)
    ├── affichage.c            # Rendu graphique console sans scintillement et écoute clavier
    └── affichage_console.c    # Implémentation des primitives console Windows
```

---

## 🚀 Compilation et exécution

### Prérequis

* Système d'exploitation **Windows** (requis pour `<conio.h>` et `affichage_console.h`).
* Compilateur C (**GCC / MinGW** via VS Code ou Code::Blocks).

### Compiler depuis le terminal

Placez-vous à la racine du dépôt et exécutez :

```bash
gcc -Wall -Wextra -Iinclude src/main.c src/simulation.c src/affichage.c src/affichage_console.c -o EcoBots.exe
```

### Lancer la simulation

```bash
./EcoBots.exe
```

---

## ✨ Extensions & Évolutions intégrées

En complément du cahier des charges de base, le projet intègre les fonctionnalités suivantes :

1. **🔋 Gestion énergétique & Recharge intelligente :** Suivi du niveau de batterie du drone et des robots, déploiement de **stations de recharge** (`S`) et retour automatique par plus court chemin (**BFS**) en cas de batterie faible.
2. **♻️ Typologie des déchets & Statistiques :** Classification des déchets (*Verre, Plastique, Métal, Papier*) avec barème de points et tableau de bord en temps réel (déchets détectés, collectés par type et score global).
3. **🗺️ Génération aléatoire de la réserve :** Création procédurale du terrain à chaque partie (obstacles, centre de collecte, station de recharge et déchets initiaux) en garantissant l'accessibilité des zones.
4. **🤖 Mode Automatique & Coopération Multi-Robots :** Patrouille intelligente du drone (balayage optimisé avec contournement d'obstacles par BFS) et coordination des robots via attribution de cibles exclusives.

---

## 📅 Jalons du projet

* **09/11/2026 :** Lancement du projet et analyse du cahier des charges.
* **23/11/2026 :** Rendu de conception à mi-parcours (planning, logigrammes, structures de données).
* **02/12/2026 :** Intégration des nouvelles exigences client (mode autonome et flotte multi-robots).
* **14/12/2026 :** Rendu final du code source et du compte rendu technique.
* **Janvier 2027 :** Soutenances devant le jury.

---

## 👥 L'équipe (ING1 — ECE)

| Membre | Rôle & Responsabilités |
| :--- | :--- |
| **Tao Defforge** | **Lead Dev & Architecte** — Architecture modulaire, structures multi-robots, moteur de simulation (`simulation.c`) et graphes d'appels. |
| **Timothée Kammerer** | **Développeur IHM** — Affichage console anti-scintillement, jauges, tableau de bord et gestion clavier non bloquante (`affichage.c`). |
| **Maxence Le Bris--Barbleu** | **Concepteur Algorithmique** — Algorithmes BFS d'autonomie/coopération et extensions (batteries, statistiques, carte aléatoire). |
| **Thomas Loulergue** | **Chef de Projet & Qualité** — Planification réelle, cahier de tests, documentation finale et soutenance. |