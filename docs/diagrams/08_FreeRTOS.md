# FreeRTOS et objets actifs

**Proposition de travail pour le STM32G431.** La mission décide quelle canette traiter. Mouvement garantit le suivi des roues et peut arrêter le robot même si la mission tarde. Les trois autres tâches alimentent ces décisions et gèrent les échanges avec l’extérieur.

[Ouvrir les cinq vues draw.io](08_FreeRTOS.drawio) · [Cahier des charges](../../Informatics/specifications.md#freertos-et-objets-actifs) · [FSM de mission](03_State_machine.md)

| Vue | Question pour la revue |
| --- | --- |
| 01 · Tâches et contextes | Qui possède chaque périphérique et chaque état ? |
| 02 · Flux | Quelles données peut-on remplacer et quels événements faut-il conserver ? |
| 03 · Approche | Quand la mission peut-elle lancer une mesure de couleur ? |
| 04 · Perte et arrêt | Comment empêcher la reprise d’une ancienne consigne ? |
| 05 · Cadence | Où mesurer la gigue et le délai de réaction ? |

## Point de départ

Dans [app_freertos.c](../../Informatics/Core/Src/app_freertos.c#L90), une seule tâche applicative enchaîne console, OTA, moteurs, LiDAR, bouton et alimentation. Elle attend ensuite 5 ms. L’intervalle entre deux mises à jour moteur inclut donc le temps de toute la boucle. [main.c](../../Informatics/Core/Src/main.c#L254) crée aussi une tâche par défaut qui attend 1 ms en boucle.

Deux dépendances sont à lever avant de répartir les tâches. La [console](../../Informatics/app/shell.c#L80) commande directement les moteurs. Le [service LiDAR](../../Informatics/app/lidar_app.c#L132) transmet sur UART3 avec un appel bloquant, sur la même liaison que [l’OTA](../../Informatics/app/ota.c#L53). Une émission lente peut ainsi retarder le traitement suivant.

## Répartition proposée

Chaque objet actif possède son état et consomme sa propre file. Une tâche peut dormir entre deux réveils. Une fois réveillée, elle borne le travail effectué avant de rendre la main. Le BSP garde les interruptions et les tampons matériels. Les adaptateurs FreeRTOS portent les files et réveils, les fonctions App portables traitent les événements.

| Tâche | Réveil et priorité relative proposés | Données et actions dont elle est responsable |
| --- | --- | --- |
| **Mouvement** | Haute, échéance absolue toutes les 5 ms et réveil sur arrêt | Lit les encodeurs, calcule la pose, applique la régulation et commande les roues. Vérifie la validité temporelle des consignes. |
| **LiDAR** | Intermédiaire, données disponibles ou échéance de vidage | Vide le tampon USART1 par lots bornés, assemble les scans et publie des observations datées. |
| **Capteurs** | Intermédiaire, mesure prête, échéance ou demande | Sérialise les accès aux ToF et au capteur couleur. Conserve les mesures gauche et droite et signale les erreurs. |
| **Mission** | Intermédiaire, événement ou échéance de la FSM | Possède le repère XY, les canettes, les zones et la cible. Calcule les consignes de navigation, pilote la pince et demande les lectures couleur. |
| **Services** | Basse, commandes et échéances de maintenance | Sérialise les émissions, traite la console et l’OTA, surveille l’énergie et gère la signalisation. |

La séparation LiDAR / Capteurs protège la réception série pendant les échanges I²C. Réévaluer ce découpage après mesure des piles et du temps processeur. La surveillance du bouton et la réception de STOP doivent rester réactives pendant un transfert. Si la tâche Services tarde à décoder STOP, prévoir un chemin de réception prioritaire. Réserver la mise à jour OTA au robot immobilisé.

## Contrats d’échange proposés

| Producteur → consommateur | Support et contenu | En cas de retard ou de saturation |
| --- | --- | --- |
| BSP USART1 → LiDAR | Tampon circulaire existant et signal de réveil. Un signal peut couvrir plusieurs octets. | Compter les pertes, invalider le scan tronqué et se resynchroniser. |
| LiDAR → Mission | Emplacements statiques avec numéro et date du scan, validité, angles et distances. Mission restitue l’emplacement après lecture. | Garder intact tout emplacement en lecture. Signaler les pertes. Un scan incomplet ne valide jamais la fin du relevé. |
| Mouvement → Mission | Dernière pose datée en mm et degrés. Événements de fin de mouvement identifiés dans la file Mission. | Remplacer une ancienne pose. Pour le relevé initial, scanner à l’arrêt. En mouvement, contrôler l’écart temporel entre pose et scan. |
| Mission → Mouvement | Dernière consigne datée, identifiant de manœuvre et durée de validité. | Remplacer une consigne périmée. À expiration sans renouvellement, arrêter et signaler la cause. |
| Mission ↔ Capteurs | Demande couleur identifiée, réponse datée et validité. Dernières mesures ToF par côté. | Écarter les réponses d’une ancienne demande. Une couleur incertaine relance une lecture à l’arrêt. |
| Services → Mission | Commandes de départ, mode et diagnostic. Mission arbitre entre conduite manuelle et autonomie. | Refuser explicitement la commande si la file est pleine. |
| Services → Mouvement | Arrêt mémorisé et réveil prioritaire hors file normale. | L’arrêt prime sur toute consigne. Invalider les commandes précédentes et exiger une autorisation de reprise. |
| Tâches → Services | Télémétrie bornée pour émission asynchrone. | Supprimer les données de diagnostic anciennes avant de bloquer un producteur. |

Une fin de mouvement ou une réponse attendue doit rester disponible jusqu’à sa prise en compte. Si la file Mission est pleine, le producteur conserve le résultat associé à sa requête et retente la notification. Limiter à une opération en cours par interface pour ce premier modèle. Prévoir une échéance de surveillance côté Mission.

## Contraintes à vérifier

- **Temps.** Le tick vaut 1 ms. Les 5 ms de Mouvement sont une cible de départ. Mesurer l’intervalle réel, le temps maximal de calcul et les dépassements sous charge. L’attente périodique absolue est désactivée dans la [configuration actuelle](../../Informatics/Core/Inc/FreeRTOSConfig.h#L92). Un réveil STOP doit pouvoir interrompre l’attente.
- **Réception.** À 115 200 bit/s en 8N1, le débit maximal est de 11 520 octets/s. Les 1 023 places utiles du [tampon USART1](../../Informatics/bsp/bsp_lidar_g4.c#L9) se remplissent en environ 89 ms à débit continu, tampon initialement vide. Mesurer la marge réelle en comptant les débordements et l’occupation maximale.
- **Mémoire.** Le projet autorise l’allocation dynamique et désactive la statique. Le tas FreeRTOS configuré vaut 10 Kio. Pour la cible statique, activer le support requis, inventorier les tâches système et migrer les créations dynamiques, y compris la tâche par défaut si elle est conservée. Additionner piles, blocs de contrôle, files, tampons, carte et autres données dans le bilan RAM de l’éditeur de liens. Mesurer les marges de pile en charge avant de fixer les tailles.
- **Interruptions.** Vérifier les priorités NVIC avant tout appel FreeRTOS depuis une interruption. Le seuil configuré vaut 5. Confirmer le routage des deux ToF et du défaut moteur, notamment le partage de la ligne EXTI12 relevé dans le [dossier matériel](README.md).
- **Mission.** Le nombre de canettes est inconnu. Distinguer capacité par scan, capacité de la carte et fin de couverture. Une capacité atteinte doit signaler une saturation. La réaction aux murs, le dégagement après le bleu et la reprise après STOP restent à décider.

## Ordre d’intégration et critères de revue

1. **Mesurer la boucle actuelle.** Relever les intervalles moteur, les pertes UART et la durée des émissions avec puis sans télémétrie. Conserver cette référence.
2. **Isoler Mouvement.** Faire passer toutes les commandes par son interface. Injecter une rafale de commandes puis STOP. Vérifier qu’une ancienne consigne ne redémarre jamais les roues et mesurer le délai de freinage.
3. **Brancher Mission et LiDAR.** Rejouer des scans avec occultation, perte de cible et canettes déjà traitées. Vérifier la réacquisition de la même cible, le rejet des scans incomplets et la réaction à une carte pleine.
4. **Intégrer Capteurs et Services.** Tester une réponse couleur tardive, un bus indisponible et une file pleine pendant une approche. Vérifier la cohérence de la FSM et les marges de temps et de mémoire.

Les [exemples d’objet actif](04_Active_object_example.md) et le [chronogramme ToF](05_TIMING_DIAGRAM.md) illustrent des hypothèses antérieures. Les deux ToF avant du robot sont orientés vers l’extérieur. Leur rôle exact dans l’arrêt sur obstacle doit être validé sur le montage.
