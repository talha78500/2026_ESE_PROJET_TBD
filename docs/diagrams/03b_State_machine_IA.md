# 3b. Machine à états de la mission, avec l'IA intégrée

Proposition de Salim, à discuter avec l'équipe. **Ce fichier ne remplace pas**
[03_State_machine.md](03_State_machine.md) : il reprend sa partie A et montre où
l'IA (politique apprise par renforcement, `Simulation/`) se branche.

Code couleur : 🟩 **EXISTANT** (code qui tourne) · 🟦 **PRÉVU** · 🟥 **À DÉCIDER (TODO)** · 🟪 **IA**.

---

## Idée en une phrase

L'IA ne remplace **pas** la machine à états. Elle remplace **un seul état** : l'approche
de la canette. La machine à états garde la mission : quelle canette viser, lire la couleur,
ignorer les bleues, attraper, transporter et déposer.

| Qui | Décide quoi |
|---|---|
| Machine à états (`app.c`) | **Quelle** canette viser, quand ouvrir et fermer les bras, quand reculer |
| IA (`ia_policy.c`, réseau généré par X-CUBE-AI) | **Comment** rouler jusqu'à la canette sans toucher les autres, et s'aligner devant le capteur couleur |
| Secours classique | Si l'IA échoue (temps dépassé, IA indisponible), approche « à la main » existante |

---

## Machine à états

```mermaid
stateDiagram-v2
    direction LR
    [*] --> INIT
    INIT --> ATTENTE_DEPART : Initialisation réussie
    ATTENTE_DEPART --> DETECTION : Commande de départ
    DETECTION --> REPOSITIONNEMENT : Scan terminé [pas assez de canettes en mémoire]
    REPOSITIONNEMENT --> DETECTION : Nouveau point atteint
    DETECTION --> SELECTION : Scan terminé

    SELECTION --> FIN_MISSION : [plus aucune canette non identifiée]
    SELECTION --> APPROCHE_IA : [canette non identifiée] / choisir la plus proche, bras fermés

    state APPROCHE_IA {
        direction LR
        [*] --> BRAS_FERMES
        BRAS_FERMES --> BRAS_OUVERTS : distance cible < 35 cm / ouvrir à 45°
        BRAS_OUVERTS --> BRAS_FERMES : distance cible > 35 cm / fermer
    }
    note right of APPROCHE_IA
        IA : toutes les 100 ms,
        20 valeurs -> réseau -> 1 action parmi 6
    end note

    APPROCHE_IA --> IDENTIFICATION : Canette entre les bras, devant le capteur [écart latéral < 2 cm]
    APPROCHE_IA --> APPROCHE_CLASSIQUE : [délai dépassé] ou [IA indisponible]
    APPROCHE_IA --> ARRET_SECURITE : ToF avant ou anti-chute déclenché
    APPROCHE_CLASSIQUE --> IDENTIFICATION : Robot en position de lecture
    ARRET_SECURITE --> SELECTION : Obstacle dégagé

    IDENTIFICATION --> IDENTIFICATION : [couleur incertaine] / relire
    IDENTIFICATION --> IGNORER_BLEU : [bleue] / marquer « bleue » dans la carte
    IDENTIFICATION --> SAISIE : [rouge ou verte] / fermer les bras

    state IGNORER_BLEU {
        direction LR
        [*] --> RECUL_BRAS_OUVERTS
        RECUL_BRAS_OUVERTS --> FERMER_BRAS : bleue sortie des bras (~17,5 cm devant le centre)
    }
    IGNORER_BLEU --> SELECTION : Bras fermés

    SAISIE --> TRANSPORT : Fermeture terminée
    TRANSPORT --> DEPOT : Zone correspondante atteinte
    DEPOT --> RECUL : Ouverture terminée / canette livrée
    RECUL --> SELECTION : Recul terminé
    FIN_MISSION --> [*]
```

### Statut de chaque état

| État | Statut | Remarque |
|---|---|---|
| INIT, ATTENTE_DEPART, DETECTION, REPOSITIONNEMENT, SELECTION | 🟦 PRÉVU | Repris du diagramme 03 de l'équipe |
| **APPROCHE_IA** | 🟪 IA, testé en simulation | 92 % d'approches réussies, 68 % de missions complètes (6 canettes) dans `Simulation/` |
| Ouverture des bras à 35 cm | 🟦 PRÉVU | Décidé par la machine à états, **pas** par l'IA. L'IA reçoit seulement l'état des bras |
| APPROCHE_CLASSIQUE | 🟩 EXISTANT en partie | `target.c` (testé sur Nucleo-L476). C'est le secours si l'IA échoue |
| IDENTIFICATION | 🟩 EXISTANT en partie | Vote couleur de `target.c` |
| IGNORER_BLEU (recul bras ouverts) | 🟦 PRÉVU | Testé en simulation : c'est ce qui fait passer les missions réussies de 15 % à 66 % |
| ARRET_SECURITE | 🟥 TODO | Seuils ToF et anti-chute à définir |
| SAISIE, TRANSPORT, DEPOT, RECUL | 🟦 PRÉVU | Le transport n'est **pas** fait par l'IA (pour l'instant) |

---

## Ce que l'état APPROCHE_IA échange avec le reste

### Entrées du réseau (20 valeurs, à recalculer toutes les 100 ms)

| # | Valeur | D'où elle vient sur le vrai robot | Statut |
|---|---|---|---|
| 0 | Distance à la cible (m) | Position de la canette (carte) − position du robot (odométrie) | 🟥 TODO avec Amr : format de la carte et de la pose |
| 1 | Angle de la cible vu du robot (rad, entre −π et π) | Pareil | 🟥 TODO avec Amr |
| 2 | Distance devant le châssis (m, 0 à 0,30) | ToF ou proximité de l'APDS-9960 | 🟥 TODO : quel capteur exactement |
| 3 | Bras ouverts (0 ou 1) | Machine à états | 🟦 PRÉVU |
| 4–19 | 16 secteurs LiDAR : distance mini de chaque secteur de 22,5° (m, 0 à 2) | `lidar.c` : regrouper les ~600 points d'un tour | 🟦 PRÉVU (le tour LiDAR est 🟩 EXISTANT) |

⚠️ Les entrées doivent être calculées **exactement comme dans la simulation** : mêmes unités
(mètres, radians), même ordre, et le secteur 0 commence à −180° (derrière le robot).
Sinon le réseau reçoit n'importe quoi.

### Sortie du réseau : 1 action parmi 6

| Action | Roue gauche (m/s) | Roue droite (m/s) |
|---|---|---|
| 0 tout droit | 0,15 | 0,15 |
| 1 avance + gauche | 0,10 | 0,15 |
| 2 avance + droite | 0,15 | 0,10 |
| 3 pivote à gauche | −0,15 | 0,15 |
| 4 pivote à droite | 0,15 | −0,15 |
| 5 recule | −0,10 | −0,10 |

🟥 **TODO :** `motor.c` prend des vitesses en **pour mille de PWM** (`motor_set_speed`), pas en m/s.
Il faut soit étalonner « m/s → ‰ », soit ajouter une consigne de vitesse en m/s (boucle PI sur les encodeurs).

### Dans FreeRTOS

🟥 **TODO avec Yahya :** où tourne l'inférence (tâche dédiée ou dans la tâche APP), période de 100 ms,
priorité, et taille de pile. Le réseau fait environ 5 900 poids : environ 23 Ko de Flash en float,
environ 6 Ko en int8, et moins de 1 Ko de RAM pour le calcul. Ça tient dans le G431
(128 Ko de Flash, 32 Ko de RAM). **Règle du prof : l'IA tourne sur le STM32, pas sur le nRF52840.**
