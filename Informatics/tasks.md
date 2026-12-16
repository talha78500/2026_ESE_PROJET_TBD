# Responsabilités logiques et tâches FreeRTOS du STM32

Le découpage cible conserve **11 responsabilités logiques**, hébergées par **5 tâches FreeRTOS** sur le STM32. La [FSM de mission](../docs/diagrams/03_State_machine.md) décrit le tri autonome. **MODE** décide qui commande le robot et **MISSION** exécute la FSM lorsque le mode autonome est actif. Le Nordic apparaît comme un équipement externe relié par UART. Voir également le [cahier des charges](specifications.md#freertos-et-objets-actifs).

## Les 11 responsabilités logiques

| Responsabilité logique | Rôle et déclenchement | Lien avec la FSM |
| --- | --- | --- |
| **MODE** | Traite les demandes de changement de mode ou de départ. Révoque l’autorisation du mode précédent, demande l’arrêt, annule ses commandes en attente et attend la confirmation de MOTION avant d’autoriser le nouveau mode. | Supervise le cycle de vie de MISSION. Le passage en manuel clôt la mission. Le retour en autonome attend un nouveau START. |
| **MISSION** | Se réveille sur événement ou échéance. Possède l’état de mission, la carte des canettes, les zones et la cible active. Intègre les scans du relevé avec l’odométrie via la localisation, choisit la canette en attente la plus proche et applique le tri selon la couleur. | Exécute la [FSM globale](../docs/diagrams/03_State_machine.md). Elle envoie les demandes aux autres tâches et décide des transitions à partir de leurs résultats. |
| **NAVIGATION** | Exécute une seule manœuvre à la fois sur demande de MISSION. Guide le robot vers un point XY ou approche la cible sélectionnée à partir des nouvelles observations. Utilise la pose de MOTION et lui envoie les consignes de déplacement. | Sert au **REPOSITIONNEMENT**, à l’**APPROCHE**, à la **RÉACQUISITION**, au **TRANSPORT** et au **RECUL**. Rapporte la progression, la perte de cible et la fin ou l’échec de la manœuvre. |
| **MOTION** | Lit les deux encodeurs, calcule l’odométrie et régule les roues à cadence régulière. Possède la commande moteur. Publie la pose datée et l’état d’immobilité. Traite STOP par un réveil prioritaire. | Confirme l’arrêt pour MODE et pour le passage en **IDENTIFICATION**. Au nouveau START, applique la pose initiale demandée par MISSION et en confirme la prise en compte. |
| **LIDAR** | Se réveille lorsque des octets sont disponibles dans le tampon du BSP. Décode par lots bornés et publie les observations de canettes avec leur date et leur validité. | Fournit les scans du relevé en **DÉTECTION** et les observations fraîches utilisées par NAVIGATION en **APPROCHE** et **RÉACQUISITION**. |
| **TOF** | Gère les deux capteurs avant. Traite les échéances d’acquisition et les mesures disponibles. Publie la distance datée et la validité pour chaque côté. | Informe NAVIGATION de la proximité d’un obstacle pendant les déplacements. La réaction du robot à un obstacle reste à définir. |
| **COLOR** | Gère le capteur couleur. Traite une demande de MISSION et renvoie le résultat associé, y compris si la couleur est incertaine. | Intervient en **IDENTIFICATION**, après confirmation de l’immobilité. Une lecture incertaine entraîne une nouvelle demande à l’arrêt. |
| **GRIPPER** | Possède le servo. Attend une commande d’ouverture ou de fermeture autorisée par le mode actif et renvoie un résultat au demandeur. Le critère de fin de manœuvre dépend du statut disponible ou d’un délai à valider. | La fin de fermeture permet à MISSION de passer de **SAISIE** à **TRANSPORT**. La fin d’ouverture permet d’enregistrer la livraison et de passer de **DÉPÔT** à **RECUL**. |
| **COMMS** | Gère la console, la liaison UART avec le Nordic et le débit de télémétrie. Décode les requêtes et les transmet à leur destinataire. Une commande manuelle vers MOTION ou GRIPPER doit porter l’autorisation du mode actif. | Transmet START et les changements de mode à MODE. Envoie STOP directement à MOTION et publie l’état de mission pour le diagnostic. |
| **POWER** | Surveille le bouton, la batterie et le chargeur. Gère le NeoPixel à partir de l’état publié par MODE et MISSION. Se réveille sur événement matériel ou échéance de surveillance. | Fournit les événements d’alimentation à MODE, dont la batterie faible. La réaction de la FSM à une batterie faible reste à valider. |
| **MAINTENANCE** | Traite les demandes de diagnostic et de calibration qui requièrent un accès exclusif, et prépare la mise à jour OTA. Attend l’autorisation de MODE et l’immobilité avant une opération qui prend le contrôle des ressources. Pour l’OTA, coordonne avec COMMS la libération de l’UART puis lance le passage au bootloader. | Intervient en mode maintenance, avec la mission arrêtée. Le bootloader s’exécute après le redémarrage, hors de ces tâches FreeRTOS. |

## Les 5 tâches FreeRTOS cibles

Le code de référence est la [branche localisation au commit `c98dd55`][ref].
Elle exécute actuellement la console, l’OTA, les moteurs, l’approche,
la mission, le LiDAR et l’alimentation dans une boucle `RobotTask`,
suivie d’une attente de 5 ms. Le tableau indique les responsabilités à
extraire de cette boucle et les points d’intégration dans le code.
[Point d’entrée FreeRTOS][rtos]

| Tâche FreeRTOS | Modules logiques hébergés | Rôle et états de la FSM | Code de référence sur `localisation` |
| --- | --- | --- | --- |
| **MOTION** | MOTION | Exécute les consignes, régule les roues, publie la pose et confirme l’arrêt. À **ATTENTE DÉPART**, applique la pose initiale sur demande. Signale la fin du mouvement pour **REPOSITIONNEMENT**, **APPROCHE**, **TRANSPORT** et **RECUL**. Confirme l’immobilité avant **IDENTIFICATION**. STOP reste prioritaire quel que soit l’état. | [`app/motor.c`][motor] pour `motor_update()`, l’odométrie et les manœuvres, [`bsp/motor_drv.c`][motor-drv] pour le pilotage matériel. Les appels directs actuels depuis la console et l’adaptateur de mission devront passer par la commande de cette tâche. |
| **LIDAR** | LIDAR | Vide le tampon USART1 et publie les observations valides et datées. Fournit les scans à **DÉTECTION** et les observations de suivi à **APPROCHE** et **RÉACQUISITION**. La branche consomme aussi un scan à **REVISÉE**, avant l’approche finale. | [`app/lidar_app.c`][lidar-app] pour `lidar_app_process()` et `lidar_app_get_cans()`, [`bsp/bsp_lidar_g4.c`][lidar-bsp] pour la réception, [`lidar.c`][lidar] et [`lidar_cans.c`][cans] pour le décodage et la détection. |
| **SENSORS** | TOF, COLOR | Sérialise l’accès à I²C1. Traite les échéances des ToF pendant les déplacements et les demandes couleur en **IDENTIFICATION**, après confirmation de l’immobilité. Renvoie le résultat à MISSION, qui décide de la transition. Une lecture couleur doit laisser assez de temps aux acquisitions ToF. | [`app/color_reader.c`][color], [`app/color_id.c`][color-id] et [`bsp/apds9960.c`][apds] pour la couleur. [`Core/Src/vl53l0x.c`][tof] est une base à vérifier pour les ToF. Ce pilote est absent du [build applicatif de référence][build-cube] et son intégration reste à réaliser. |
| **MISSION** | MODE, MISSION, NAVIGATION, GRIPPER | Attend les requêtes de mode, les événements et les échéances de la FSM. Exécute le tri de **ATTENTE DÉPART** à **FIN MISSION**, possède la carte et la cible, et héberge les manœuvres de navigation. Pilote la pince en **SAISIE** et **DÉPÔT**. En manuel, traite les demandes de pince autorisées et maintient la mission arrêtée. | [`app/mission.c`][mission] pour la FSM, [`app/mission_robot.c`][adapter] pour l’adaptateur `mission_ops_t`, [`app/localization.c`][loc] pour la carte, [`app/approach.c`][approach] pour les manœuvres, [`app/servo.c`][servo] et [`bsp/servo_drv.c`][servo-bsp] pour la pince. La gestion des modes reste à intégrer. La carte de test est actuellement détenue par [`shell.c`][shell]. |
| **SERVICES** | COMMS, POWER, MAINTENANCE | Gère les entrées opérateur, la télémétrie, l’alimentation, le NeoPixel et la maintenance. Transmet START et les changements de mode à MISSION. L’arrêt transmis à MOTION doit rester réactif même pendant des échanges longs. La batterie faible et le passage en maintenance relèvent de la supervision de la mission. | [`app/shell.c`][shell] et [`bsp/uart_console.c`][console] pour la console, [`app/ota.c`][ota] pour la bascule au bootloader, [`app/power.c`][power] et [`app/battery.c`][battery] pour l’énergie. Le routage des commandes, l’émission asynchrone et la signalisation applicative restent à intégrer. |

### Écarts entre la référence et la cible

- La FSM de la branche passe par `ST_REVISEE` et `ST_APPROCHE_FINALE`. Elle réalise un nouveau scan à l’arrêt entre deux manœuvres. Le diagramme cible décrit **RÉACQUISITION** si la cible est perdue pendant le suivi. L’approche actuelle tourne puis avance en ligne droite. [FSM de référence][mission] · [Approche actuelle][approach]
- La branche démarre la sélection dès qu’une canette en attente est disponible et possède une mémoire limitée à trois canettes. La cible passe à **SÉLECTION** après la fin du relevé et accepte un nombre indéterminé de canettes dans la limite de la mémoire prévue. Le critère de fin du relevé et la gestion de la saturation restent à définir. [FSM de référence][mission] · [Capacité de la carte][loc-h]
- La branche fait passer la canette bleue par **RECUL** et considère la manœuvre de pince terminée après 800 ms. Le diagramme cible conserve **IGNORER BLEU** et laisse le dégagement à définir. Le passage par un événement de fin de pince reste à intégrer, avec une temporisation ou un retour validé. [FSM de référence][mission]
- L’IA reste une option expérimentale du module **NAVIGATION**, hébergé dans la tâche **MISSION**. Elle n’est pas dans la branche `localisation`. L’approche classique est la référence d’intégration. L’option IA propose une consigne à MOTION avec une période de décision de 100 ms à valider. MISSION conserve le choix de la cible et de l’action de pince. [Politique IA expérimentale][ia]

## Règles d’intégration

- **Nouveau départ autonome.** L’opérateur replace le robot au repère de départ avec le cap connu. Sur START, MISSION efface la carte et la cible du run précédent, demande la pose initiale à MOTION et attend sa confirmation avant le relevé. Les coordonnées configurées des zones sont réutilisées.
- **Carte et suivi.** MISSION fige les positions de référence à la fin du relevé et met ensuite à jour les statuts. NAVIGATION suit la même cible à partir des observations fraîches sans réécrire sa position de référence. Le nombre de canettes est indéterminé. Le critère de fin du relevé et les capacités du détecteur et de la carte restent à fixer.
- **Autorisation des commandes.** En manuel, les consignes de déplacement proviennent de COMMS. En autonome, elles proviennent de NAVIGATION. MOTION vérifie l’autorisation et rejette les anciennes commandes après un changement de mode ou un STOP. STOP s’applique dans les deux modes.
- **Échanges.** Identifier les demandes et leurs résultats pour écarter une réponse tardive d’une manœuvre précédente. Les mesures et poses utilisent une référence temporelle commune. Les interruptions et tampons matériels relèvent du BSP. Si TOF et COLOR partagent un bus, leurs accès doivent être sérialisés sans faire manquer l’échéance ToF.
- **À dimensionner.** Les périodes, priorités, délais, tailles de pile et capacités de files restent à fixer à partir de mesures. Les [vues FreeRTOS](../docs/diagrams/08_FreeRTOS.md) illustrent les échanges. Le tableau ci-dessus fixe la correspondance avec les onze modules logiques.

[ref]: https://github.com/talha78500/2026_ESE_PROJET_TBD/tree/c98dd55c1550683b5534494f514ddb44fcc9c7c5
[rtos]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/Core/Src/app_freertos.c
[motor]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/motor.c
[motor-drv]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/bsp/motor_drv.c
[lidar-app]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/lidar_app.c
[lidar-bsp]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/bsp/bsp_lidar_g4.c
[lidar]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/components/lidar/STM32_implementation/App/lidar.c
[cans]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/components/lidar/STM32_implementation/App/lidar_cans.c
[color]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/color_reader.c
[color-id]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/color_id.c
[apds]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/bsp/apds9960.c
[tof]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/Core/Src/vl53l0x.c
[build-cube]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/cmake/stm32cubemx/CMakeLists.txt
[mission]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/mission.c
[adapter]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/mission_robot.c
[loc]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/localization.c
[loc-h]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/localization.h
[approach]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/approach.c
[servo]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/servo.c
[servo-bsp]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/bsp/servo_drv.c
[shell]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/shell.c
[console]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/bsp/uart_console.c
[ota]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/ota.c
[power]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/power.c
[battery]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/c98dd55c1550683b5534494f514ddb44fcc9c7c5/Informatics/app/battery.c
[ia]: https://github.com/talha78500/2026_ESE_PROJET_TBD/blob/b229490ad7b1855566a909821ff1afa1f303f1c0/Informatics/app/ia_policy.c
