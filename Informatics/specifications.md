# Cahier des charges — Architecture logicielle

> **Document en cours de rédaction.** Les choix d’architecture établis sont
> résumés ci-dessous. Les points indiqués « À détailler » ou « À confirmer »
> restent ouverts.

## Le projet en bref

Le logiciel embarqué du robot sous STM32 lit les capteurs, traite leurs
mesures et commande les actionneurs. La couche **App** porte la logique du
robot et la couche **BSP** prend en charge les accès matériels. Le logiciel
adoptera un fonctionnement **événementiel**, avec **FreeRTOS** et des
**objets actifs**. La répartition des tâches et la distribution des
événements restent à définir.

## Sommaire

- [Architecture](#architecture)
- [Diagrammes](#diagrammes)
- [Organisation App et BSP](#organisation-app-et-bsp)
- [FreeRTOS et objets actifs](#freertos-et-objets-actifs)
- [Composants et interfaces](#composants-et-interfaces)
- [Localisation](#localisation)
- [Catalogue des diagrammes](#catalogue-des-diagrammes)

## Architecture

| Élément | Rôle |
| --- | --- |
| **App globale** | Coordonne les composants et porte le comportement du robot. |
| **App par composant** | Traite les données ou les commandes du composant. Sa logique reste portable et indépendante du système d’exploitation temps réel. |
| **BSP global et BSP par composant** | Regroupent les accès au matériel. Chaque plateforme fournit sa propre implémentation des interfaces nécessaires. |
| **FreeRTOS et objets actifs** | Structurent l’exécution événementielle. Les traitements des composants effectuent un travail borné et rendent la main sans attendre les données ni le matériel. |

Consulter l’[organisation des modules](#organisation-app-et-bsp), les
[contraintes d’exécution](#freertos-et-objets-actifs) et le
[périmètre des composants](#composants-et-interfaces).

## Diagrammes

| Vue | Question à laquelle elle répond |
| --- | --- |
| **Système, électrique, couches logicielles et modules** | Quels sont les sous-systèmes, leurs connexions et leurs dépendances ? |
| **Flux de données, machines à états et exemple d’objet actif** | Comment les mesures deviennent-elles des décisions puis des commandes, et comment chaque comportement évolue-t-il ? |
| **Tâches et séquences ciblées** | Où s’exécutent les traitements et comment les participants se coordonnent-ils dans les scénarios qui le nécessitent ? |
| **Chronogrammes** | L’organisation des tâches respecte-t-elle les périodes et les délais de réaction une fois ceux-ci définis ? |

Commencer par la vue système, les couches logicielles et les flux. Les
machines à états décrivent ensuite le comportement, et les séquences
complètent les scénarios dont les échanges demandent une clarification.
Le [catalogue des diagrammes](#catalogue-des-diagrammes) précise le
contenu attendu et l’ordre de travail complet.

## Organisation App et BSP

| Niveau | Application — App | Accès matériel — BSP |
| --- | --- | --- |
| Par composant | `component.c` et `component.h` | `bsp_component.c` et `bsp_component.h` |
| Global | `app.c` et `app.h` | `bsp.c` et `bsp.h` |

Les noms `component` et `bsp_component` sont à adapter au composant concerné.

Chaque composant expose une interface BSP commune. Un BSP peut avoir
plusieurs implémentations selon la plateforme. Chaque compilation en
sélectionne une seule par composant. Le LiDAR utilise déjà le même
analyseur de trames sous Linux et sur STM32, avec un BSP propre à chaque
plateforme. Voir la [structure du composant LiDAR](components/lidar/README.md)
et le [diagramme des couches à produire](#vue-densemble-et-structure).

## FreeRTOS et objets actifs

La logique portable des composants reste indépendante de FreeRTOS. Chaque
appel de traitement effectue un travail borné, rend la main sans attendre
les données ni le matériel et conserve son état si le traitement doit se
poursuivre lors d’un appel ultérieur. Les interruptions, le DMA et la
gestion des tampons propres à la plateforme relèvent du BSP. Le code
embarqué des composants n’utilise pas d’allocation dynamique.

### Décisions à détailler

La [proposition FreeRTOS](../docs/diagrams/08_FreeRTOS.md) et ses
[cinq diagrammes](../docs/diagrams/08_FreeRTOS.drawio) servent de base
à la revue d’architecture. La répartition et les cadences proposées
restent à valider en équipe.

Les points suivants restent à définir :

- Répartition des responsabilités entre objets actifs et tâches FreeRTOS.
- Événements échangés et mécanisme de distribution.
- Files de messages, propriété des données et synchronisation.
- Priorités, périodes et contraintes de temps de réponse.
- Articulation entre interruptions, traitements différés et logique applicative.

Ces décisions alimenteront les diagrammes des
[flux et contextes d’exécution](#comportement-et-échanges).

## Composants et interfaces

- LiDAR.
- Moteur.
- Encodeur.
- Capteur de distance ToF.
- Capteur de couleur.
- Servomoteur.
- NeoPixel.
- Chargeur.
- Retour du **fuel gauge** : à confirmer.

Pour chaque composant, préciser les données et commandes échangées, leurs
unités, la convention de repère si elle s’applique, le comportement en cas
de donnée indisponible ou de défaut, et au moins une vérification observable.

### LiDAR

- **Sortie actuelle de l’analyseur.** Un point contient un angle corrigé
  dans l’intervalle [0°, 360°[ et une distance en millimètres. Une
  distance de 0 mm indique une absence de retour. Voir
  [l’interface de l’analyseur](components/lidar/STM32_implementation/App/lidar.h).
- **À préciser pour l’intégration.** Définir le zéro et le sens des angles
  dans le repère du robot, ainsi que la manière dont l’App détecte une
  donnée indisponible ou périmée.
- **Vérification proposée.** Fournir une trame en plusieurs fragments.
  Vérifier que chaque appel rend la main, qu’aucune mesure issue de cette
  trame ne sort avant réception complète et que la mesure attendue est
  produite après le dernier fragment.

## Localisation

> **Premier jet.** Les valeurs marquées `?` ou « à vérifier » ne sont pas
> confirmées. Le comportement de la mission suit la FSM
> [`03_State_machine.md`](../docs/diagrams/03_State_machine.md).

### Objectif

Le robot connaît à tout moment sa pose (`x`, `y`, `θ`) dans le repère de la
table. Il connaît aussi la position et le statut des canettes recensées, ce qui
lui permet de choisir la plus proche, de l’approcher, de la déposer dans la
zone de sa couleur et d’ignorer la bleue.

### Environnement

| Élément | Valeur | Statut |
| --- | --- | --- |
| Table | entre 1 × 1 m et 2 × 2 m, entourée de murs | taille exacte `?` |
| Départ du robot | position et orientation connues (idéalement au centre) | valeurs `?` |
| Zones rouge et verte | positions connues et fixes | coordonnées `?` |
| Canettes | au moins 3 (rouge, verte, bleue), nombre exact inconnu, diamètre de 4 à 5 cm, positions inconnues au départ | minimum décidé, maximum `?` |
| Canette bleue | identifiée puis ignorée, reste sur la table | — |

### Capteurs utilisés

| Capteur | Rôle dans la localisation | Code existant |
| --- | --- | --- |
| Encodeurs (moteur DFRobot FIT0483, 100:1) | Odométrie : pose du robot | `app/motor.c` |
| LiDAR YDLIDAR X2 (à hauteur des canettes, surélevé) | Angle et distance des canettes, puis des murs pour le recalage | `app/lidar_app.c`, `components/lidar/.../lidar_cans.c` |
| 2 ToF de distance | Derniers centimètres de l’approche, obstacles | `components/TOFF_couleur/app/target.c` (prototype) |
| ToF couleur (APDS-9960) | Couleur de la canette, à l’arrêt | `components/TOFF_couleur/app/color.c` |

### Repères et conventions

- **Repère table** : origine et axes `?`. Si la pose de départ est connue,
  l’odométrie est initialisée avec cette pose, ce qui place directement le
  robot dans le repère de la table.
- **Repère robot** (convention de `motor.c`) : X vers l’avant, Y vers la
  gauche, `θ` en radians dans [−π, π], sens antihoraire positif.
- **Unités** : millimètres et degrés ou radians, comme dans le code.
- **LiDAR** : `bearing_deg` est compté dans le sens horaire depuis le zéro
  du capteur. Le zéro pointe vers l’arrière du robot et 180° vers l’avant.
  **Modèle par défaut, à vérifier :**

  | `bearing` LiDAR | `φ` robot | Direction |
  | --- | --- | --- |
  | 180° | 0° | avant |
  | 90° | +90° | gauche |
  | 270° | −90° | droite |
  | 0° | 180° | arrière |

  Conversion : `φ = 180° − bearing`. Si le sens s’avère inversé, elle devient
  `φ = bearing − 180°`.

### Paramètres

| Paramètre | Valeur | Statut |
| --- | --- | --- |
| Résolution encodeur | 1400 ticks/tour de roue (7 paires de pôles × 2 fronts × 100, mode `TI1`) | confirmé par la fiche et le code |
| Diamètre de roue | 43,043 mm (`MOTOR_WHEEL_DIAMETER_MM`) | calibré |
| Voie | 104 mm (`MOTOR_TRACK_WIDTH_MM`) | à recalibrer |
| `d_L` (centre LiDAR → milieu de l’axe des roues, positif vers l’avant) | ≈ 58 mm (5,8359 cm) | unité à confirmer |
| Rayon de canette ajouté à la distance LiDAR | ≈ 22 mm | moyenne de 4 et 5 cm |
| Portée max de détection des canettes | 4 m | décidé ; `lidar_cans.c` est encore à 400 mm |
| Seuil d’association d’une détection à une canette mémorisée | `?` (~100 mm proposé) | à régler |

### Position d’une canette dans le repère table

```
x_can = x_robot + d_L·cos θ + (D + r_can)·cos(θ + φ)
y_can = y_robot + d_L·sin θ + (D + r_can)·sin(θ + φ)
```

`D` est la distance mesurée par le LiDAR jusqu’à la surface de la canette,
et `r_can` le rayon de la canette.

### Exigences

| ID | Exigence |
| --- | --- |
| LOC-01 | L’odométrie met à jour la pose du robot à chaque appel de `motor_update()` (toutes les 5 ms aujourd’hui). |
| LOC-02 | La pose peut être imposée (`x`, `y`, `θ`) : à l’INIT avec la pose de départ, et lors d’un recalage. |
| LOC-03 | Les scans servant à la cartographie sont faits robot arrêté. |
| LOC-04 | Les points LiDAR hors de la table (murs, extérieur) sont ignorés par la détection de canettes. |
| LOC-05 | Chaque canette détectée est convertie en coordonnées table, avec la formule ci-dessus. |
| LOC-06 | La mémoire de mission contient au moins 3 canettes (capacité max `?` ; position, couleur, statut : en attente, livrée ou ignorée) et 2 zones (position, occupée ou non). |
| LOC-07 | Une nouvelle détection est associée à la canette mémorisée la plus proche, sous le seuil d’association. Sinon, c’est une nouvelle canette. |
| LOC-08 | Une détection proche d’une canette ignorée ou livrée, ou située dans une zone, n’est jamais sélectionnée. |
| LOC-09 | La SÉLECTION choisit la canette en attente la plus proche du robot. |
| LOC-10 | En APPROCHE, le robot suit la canette par son angle et sa distance relatifs au LiDAR, pas par sa position absolue. |
| LOC-11 | Dans les derniers centimètres, les ToF de distance prennent le relais du LiDAR. |
| LOC-12 | Plus tard : le recalage de la pose sur les murs (et sur les canettes connues) corrige la dérive de l’odométrie. |

### Comportement en cas de défaut

- Relevé incomplet (par exemple moins de 3 canettes vues) : REPOSITIONNEMENT puis nouveau scan (FSM). Nombre d’essais max `?`.
- Résultat LiDAR périmé (plus de 500 ms dans `lidar_cans`) ou indisponible : le robot s’arrête `?`.
- Cible perdue pendant l’approche : RÉACQUISITION (FSM).
- Plus de 3 groupes détectés (`LIDAR_CANS_TOO_MANY`) : `?`.

### Vérifications

| Test | Résultat attendu |
| --- | --- |
| Canette devant le robot à 30 cm du centre du LiDAR | `bearing` ≈ 180°, `D` ≈ 278 mm |
| Canette à gauche du robot | `bearing` ≈ 90° (≈ 270° = sens inversé) |
| 1 m en ligne droite, répété plusieurs fois | erreur de distance `?` mm max |
| 10 tours sur place | erreur d’angle `?` ° max |
| Canette posée à une position mesurée sur la table, scan à l’arrêt | position calculée à `?` mm près |

### Points ouverts

- Nombre maximal de canettes : capacité de la mémoire et du détecteur (3 dans `lidar_cans.h`).
- Unité de `d_L`.
- Taille exacte de la table, origine du repère, pose de départ, coordonnées des zones.
- Datasheet du YDLIDAR X2 (portée minimale et maximale, précision) : seul le
  manuel de développement est dans `components/lidar/doc/`.
- Où vit la mémoire de mission (`app.c` ou module dédié) et le calcul de la pose.

## Catalogue des diagrammes

Ces vues détaillent l’[architecture](#architecture) et doivent rester
cohérentes entre elles et avec l’implémentation.

### Vue d’ensemble et structure

| Diagramme | Objectif et contenu attendu |
| --- | --- |
| **Système** | Montrer les principaux sous-systèmes, leurs responsabilités et leurs interfaces avec l’environnement. |
| **Électrique** | Décrire les connexions, alimentations et interfaces électriques entre les composants. |
| **Couches logicielles et dépendances** | Situer l’App globale, les App des composants, le BSP global, les BSP des composants, la HAL et FreeRTOS. Préciser les dépendances et les appels autorisés. |
| **Structure des modules et interfaces — OOP** | Décrire les modules, structures de données, interfaces et relations de propriété. La représentation de l’approche objet en C reste à préciser. |

### Comportement et échanges

| Diagramme | Objectif et contenu attendu |
| --- | --- |
| **Flux de données et événements** | Montrer comment les mesures deviennent des décisions puis des commandes. Identifier les producteurs et consommateurs des données et événements. |
| **Machines à états** | Décrire les états, événements déclencheurs, conditions et actions des comportements ou objets actifs concernés. |
| **Exemple d’objet actif** | Illustrer le traitement d’un événement, l’état interne et les interactions d’un objet actif avec le reste de l’application. |
| **Tâches et contextes d’exécution** | Montrer la répartition entre tâches FreeRTOS et interruptions, les files de messages et la propriété des données partagées. |
| **Séquences ciblées** | Décrire l’ordre des échanges entre composants lorsque leur coordination nécessite une explication : démarrage, détection d’obstacle ou défaillance d’un capteur, par exemple. |

**Machines à états et séquences sont complémentaires.** Une machine à états
décrit l’évolution d’un comportement. Une séquence décrit les interactions
entre plusieurs participants au cours d’un scénario. Ajouter une séquence
uniquement lorsque les échanges ou leur ordre nécessitent une clarification,
sans en produire systématiquement une pour chaque machine à états.

### Contraintes temporelles — Dans un second temps

| Diagramme | Objectif et contenu attendu |
| --- | --- |
| **Chronogramme** | Représenter les périodes d’acquisition, les périodes de contrôle et les délais de réaction une fois ces contraintes définies. Vérifier leur compatibilité avec l’organisation des tâches. |

### Ordre de travail conseillé

1. Établir la vue système et les couches logicielles.
2. Définir les flux de données et les événements.
3. Décrire les machines à états et un exemple d’objet actif.
4. Définir les tâches et les contextes d’exécution à partir de ces besoins.
5. Ajouter les séquences utiles à la compréhension des interactions.
6. Compléter les chronogrammes lorsque les contraintes temporelles sont connues.

La vue électrique et la structure des modules sont à maintenir en cohérence
avec ces choix au fil de la conception.
