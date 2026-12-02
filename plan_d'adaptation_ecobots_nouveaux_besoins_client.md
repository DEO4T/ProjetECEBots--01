# 🚨 Adaptation du Projet EcoBots — Nouveaux Besoins Client

**Contexte :** Le client (équipe enseignante) a ajouté deux exigences majeures en cours de développement :
1. **Mode de fonctionnement sélectionnable :** L'utilisateur doit pouvoir choisir entre un **mode manuel** et un **mode automatique** (sans intervention humaine pour atteindre l'objectif).
2. **Flotte multi-robots coopérative :** Il n'y a plus un seul robot de collecte, mais **plusieurs robots** disposant des mêmes capacités (déplacement, capacité de 3 déchets, batterie, dépôt au centre) qui coopèrent pour nettoyer la réserve.

---

## 📍 1. État des lieux (Où en sommes-nous ?)

* **Ce qui est déjà fait et fonctionnel :**
  * Architecture modulaire stricte (`types.h`, `simulation.h/.c`, `affichage.h/.c`, `main.c`).
  * Moteur du jeu de base (grille $32 \times 32$, drone, 1 robot, détection sur 8 cases voisines, ramassage, dépôt).
  * **Extension 1 (Batterie & Stations) :** Fonctionnelle, incluant déjà un algorithme de recherche de plus court chemin (**BFS**) vers la station de recharge.
  * **IHM Console (`affichage.c`) :** Affichage sans scintillement avec jauges de batterie et tableau de statistiques.
* **Ce qu'il restait à finir avant ce mail :**
  * Finaliser l'intégration de l'**Extension 2** (compteurs et score par type de déchet dans `simulation.c`).
  * Finaliser les tests, les graphes d'appels et le rapport final (échéance : **14/12/2026**).

---

## 🛠️ 2. Ce qu'il y a à faire techniquement (Impact sur l'architecture)

### A. Passage d'un robot unique à plusieurs robots (`types.h` et `simulation.c`)
* **Dans `include/types.h` :**
  * Définir une constante `#define NB_ROBOTS 3` (par exemple 2 ou 3 robots).
  * Dans `Simulation`, remplacer `Robot robot;` par un tableau `Robot robots[NB_ROBOTS];` (et `int robot_actif;` pour savoir quel robot est piloté en mode manuel).
  * Ajouter `bool mode_automatique;` dans `Simulation`, ainsi que `Position cible;` et `bool a_une_cible;` dans `Robot`.
* **Dans `src/simulation.c` :**
  * **Boucles sur les robots :** Toutes les fonctions qui manipulaient `sim->robot` (`init_simulation`, `deplacer_robot`, `ramasser_dechet_robot`, `deposer_dechets_centre`, `gerer_recharge`, `gerer_retour_station`) doivent désormais prendre en paramètre l'indice du robot (`int id_robot`) ou boucler sur `i` de `0` à `NB_ROBOTS - 1`.
  * **Gestion des collisions inter-robots :** Empêcher deux robots de se superposer sur la même case (sauf éventuellement sur le centre de collecte ou la station de recharge pour éviter les blocages).

### B. Implémentation du Mode Automatique et de la Coopération (`simulation.c`)
* **Réutilisation du BFS existant :** Vous avez déjà codé un algorithme BFS pour le retour automatique à la station de recharge. Il suffit de le généraliser pour chercher un chemin vers **n'importe quelle cible** (un déchet détecté, le centre de collecte `C`, ou la station `S`).
* **Logique d'autonomie d'un robot `i` à chaque tour :**
  1. **Priorité 1 (Survie) :** Batterie faible $\rightarrow$ Aller vers la station `S` (déjà codé).
  2. **Priorité 2 (Livraison) :** Si `charge_actuelle == capacite_max` (ou s'il n'y a plus de déchets détectés sur la carte et que `charge_actuelle > 0`) $\rightarrow$ Aller vers le centre de collecte `(0, 0)` pour vider sa cargaison.
  3. **Priorité 3 (Collecte coopérative) :** Chercher le déchet `DECHET_DETECTE` le plus proche et avancer d'une case vers lui.
  4. **Règle de coopération (Anti-doublon) :** Avant d'assigner un déchet à un robot, vérifier qu'aucun autre robot n'a déjà cette case comme `cible` afin de répartir efficacement le nettoyage.
* **Autonomie du Drone :** En mode automatique, le drone doit également patrouiller tout seul (ex. balayage de la grille ou déplacement vers les zones non explorées) pour révéler les déchets aux robots.

### C. Adaptation de l'IHM et des Contrôles (`affichage.c`)
* **Choix du mode :** Touche dédiée `M` en cours de simulation (et/ou menu au démarrage) pour basculer entre `[MODE MANUEL]` et `[MODE AUTO]`.
* **Pilotage en mode manuel avec plusieurs robots :** Touche `Tab` pour changer de robot actif (`robot_actif = (robot_actif + 1) % NB_ROBOTS`), afin de piloter chacun des robots avec les flèches directionnelles.
* **Affichage sur la grille et panneau latéral :** Afficher chaque robot avec un identifiant distinctif (`1`, `2`, `3` ou couleur distincte pour le robot sélectionné) et afficher dans le panneau droit le mode actuel ainsi que l'état (charge + batterie) de chacun des robots.

---

## 👥 3. Nouvelle Répartition Détaillée des Tâches (Équipe de 4)

### 💻 Tao — Lead Dev & Architecte (Structures & Moteur de base)
* **Adapter `types.h` :** Remplacer `Robot robot;` par un tableau `Robot robots[NB_ROBOTS];` (ex. 2 ou 3 robots), ajouter `bool mode_automatique;` et `int robot_actif;` dans `Simulation`, ainsi que `Position cible;` (et `bool a_une_cible;`) dans `Robot` pour coordonner leurs cibles.
* **Généraliser le moteur (`simulation.c`) :** Passer l'indice du robot (`int id_robot`) aux fonctions existantes (`deplacer_robot`, `ramasser_dechet_robot`, `deposer_dechets_centre`, `gerer_recharge`) et empêcher deux robots de se superposer sur la même case.
* **Mettre à jour l'architecture :** Intégrer les nouvelles fonctions d'autonomie dans `simulation.h`, orchestrer l'appel au mode auto dans `mettre_a_jour_simulation()`, et actualiser le graphe d'appels Draw.io.

### 🧠 Maxence — Algorithmique & Extensions (Autonomie & Coopération)
* **Coder le mode automatique (`simulation.c`) :** Généraliser l'algorithme **BFS** déjà codé pour le retour à la station afin qu'il guide chaque robot vers un déchet détecté (en contournant les obstacles), puis vers le centre de collecte `(0, 0)` dès que sa charge est pleine ou qu'il n'y a plus de déchets (et faire patrouiller le drone automatiquement en mode auto).
* **Gérer la coopération entre robots :** Avant d'assigner un déchet à un robot, vérifier qu'aucun autre robot n'a déjà cette case comme `cible` afin qu'ils se répartissent le nettoyage de la réserve efficacement.
* **Finaliser l'Extension 2 :** Terminer le branchement du calcul de points (`calculer_points_dechet()`) et des compteurs par type de déchet dans `simulation.c`.

### 🖥️ Timothée — IHM & Contrôles Clavier (`affichage.c`)
* **Gérer le choix du mode et le multi-robots au clavier :** Ajouter une touche de bascule `M` (Manuel $\leftrightarrow$ Automatique) dans `traiter_entrees_clavier()` (ou un choix au démarrage) et la touche `Tab` pour sélectionner quel robot on pilote manuellement (`robot_actif`).
* **Adapter l'affichage de la grille :** Afficher tous les robots du tableau `sim->robots[]` (ex. `1`, `2`, `3` ou `R` avec une couleur différente pour le robot sélectionné en mode manuel) sans casser le rendu anti-clignotement.
* **Mettre à jour le panneau latéral :** Afficher clairement le mode actif (`MANUEL` / `AUTO`), la charge et la batterie de chaque robot, et ajouter les nouvelles touches dans `afficher_legende()`.

### 📋 Thomas — Chef de Projet, Qualité & Documentation (Rendu final du 14/12)
* **Rédiger la justification des adaptations (exigence centrale du mail) :** Créer une sous-partie dédiée dans la section *"Modifications apportées depuis le rapport de mi-parcours"* du compte rendu final. Il faut y expliquer concrètement :
  * *Impact structurel :* Comment la séparation stricte Moteur / IHM a permis de passer d'un robot unique à un tableau `Robot robots[]` sans refondre la grille ni l'affichage.
  * *Choix algorithmique :* Pourquoi nous avons réutilisé le plus court chemin (BFS) initialement conçu pour l'extension batterie afin de garantir le déplacement autonome sans blocage sur les obstacles, et comment l'attribution de cibles exclusives évite les conflits entre robots.
* **Actualiser le planning réel :** Intégrer cette demande client survenue au 02/12 dans le diagramme de Gantt réel et tracer la réorganisation des tâches sur les deux dernières semaines jusqu'au 14/12.
* **Concevoir les nouveaux scénarios de tests et captures :** En plus des tests du jeu de base, réaliser et commenter 3 captures précises dans le dossier final :
  1. Le menu ou l'indicateur de bascule entre le **mode manuel** et le **mode automatique**.
  2. Une séquence en **mode automatique** prouvant qu'un robot rejoint un déchet détecté, le ramasse et le dépose au centre `C` sans aucune action clavier.
  3. Une séquence montrant **plusieurs robots coopérant** simultanément vers des déchets différents.
* **Finaliser le dossier et la soutenance :** Récupérer les bilans individuels à jour (intégrant la gestion de cet imprévu), vérifier le graphe d'appels final avec Tao et structurer le support de présentation pour janvier.

---

## 📅 4. Plan d'action chronologique (D'ici le 14/12)

1. **Étape 1 (Tao & Maxence — Priorité immédiate) :** Modifier `types.h` et adapter `simulation.c` pour supporter `NB_ROBOTS` + terminer l'Extension 2 (score/déchets). Pousser sur GitHub.
2. **Étape 2 (En parallèle) :**
   * **Maxence** code la logique du mode automatique (BFS multi-cibles + coopération sans conflit + patrouille drone).
   * **Timothée** adapte `affichage.c` (sélection du mode, touche `Tab`, affichage des robots et de leurs stats).
3. **Étape 3 (Intégration & Tests — Thomas + équipe) :** Vérifier que le passage Manuel $\leftrightarrow$ Automatique fonctionne à la volée, prendre les captures d'écran commentées et finaliser le compte rendu technique (en insistant sur la facilité d'adaptation grâce à la séparation Moteur / IHM).