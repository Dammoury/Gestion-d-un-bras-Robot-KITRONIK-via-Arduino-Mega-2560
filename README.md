# Contrôle d'un Bras Robotique KITRONIK (4 DDL) sous LabVIEW via Arduino Mega 2560

Mini-projet de **Master 1 (EEA / Robotique)** visant à concevoir une interface de pilotage, d'apprentissage de postures et de génération de trajectoires fluides pour un bras robotique **KITRONIK à 4 degrés de liberté** à l'aide de **LabVIEW** et d'une carte **Arduino Mega 2560**.

> 📄 **Documentation complémentaire :** L'ensemble des schémas blocs annotés, des développements théoriques et de la démarche de conception pas à pas est disponible dans le rapport détaillé : [`docs/Projet_LabVIEW_Robot_DayanMohammed.pdf`](docs/Projet_LabVIEW_Robot_DayanMohammed.pdf).

---

## Fonctionnalités principales

* **Pilotage manuel temps réel :** Contrôle articulaire indépendant des 4 servomoteurs (Base, Épaule 1, Épaule 2, Pince) via des curseurs sur la face avant.
* **Apprentissage de trajectoire (Mode Teach-In) :** Mémorisation dynamique d'une séquence de postures dans un tableau 2D ($N_{\text{positions}} \times 4$) grâce à un registre à décalage.
* **Mode Automatique avec interpolation linéaire multi-axes :** Exécution cyclique et continue entre toutes les postures enregistrées, éliminant les à-coups mécaniques sur les servomoteurs.
* **Gestion matérielle sécurisée :** Initialisation série dédiée, conversion typée des consignes PWM (`DBL` $\rightarrow$ `U16`), protection contre les tableaux vides et libération propre des ressources à l'arrêt.

---

## Architecture matérielle et brochage

| Composant | Détails / Spécifications |
| :--- | :--- |
| **Microcontrôleur** | Arduino Mega 2560 (liaison série USB / port COM avec firmware LINX) |
| **Actionneurs** | 4 servomoteurs standards ($0^\circ$ à $180^\circ$, signal PWM à $50\text{ Hz}$) |
| **Bibliothèque LabVIEW** | MakerHub / Digilent LINX (`LMH-LINX.lvlib`, `Servo.lvlib`) |

### Configuration des axes et positions initiales

| Axe du bras | Canal PWM (Arduino) | Position initiale recommandée |
| :--- | :---: | :---: |
| **Base** (rotation) | `D2` | `90°` |
| **Épaule 1** (hauteur) | `D3` | `45.45°` |
| **Épaule 2** (avancée) | `D4` | `50.91°` |
| **Pince** (préhenseur) | `D5` | `154.55°` *(fermée)* |

---

## Architecture logicielle (`BR_DayMoh.vi`)

Le programme a été construit de manière incrémentale (test LED LINX $\rightarrow$ commande d'un servomoteur $\rightarrow$ passage en multi-canaux `N Channels` $\rightarrow$ mémorisation par tableaux $\rightarrow$ interpolation linéaire) et s'articule en trois phases :

1. **Initialisation (avant la boucle `While`) :**
   * Ouverture de la liaison série (`LINX Open Serial.vi`).
   * Déclaration des 4 canaux PWM (`LINX Servo Open N Channels.vi` avec la constante tableau `[2, 3, 4, 5]`).
   * Initialisation d'un tableau 2D vide relié au registre à décalage gauche pour accumuler les postures.
2. **Boucle de contrôle principale (`While Loop` cadencée à $20\text{ ms}$) :**
   * Regroupement des 4 curseurs angulaires en un vecteur 1D instantané (`Build Array`).
   * **Structure Condition 1 (Enregistrement) :** Sur appui du bouton `OK`, concaténation de la posture courante à la fin du tableau 2D historique.
   * **Structure Condition 2 (Mode Manuel / Automatique) :** Exécution directe des curseurs (`False`) ou parcours interpolé du tableau 2D (`True`).
   * Arrêt déclenché par le bouton `Stop` **OU** par la détection d'une erreur (`OR`).
3. **Fermeture propre (après la boucle `While`) :**
   * Libération des canaux servomoteurs (`LINX Servo Close N Channels.vi`).
   * Fermeture du port série (`LINX Close.vi`) et gestion des erreurs (`Simple Error Handler.vi`).

---

## Principes théoriques implémentés

### 1. Conversion Angle ($\theta$) $\rightarrow$ Largeur d'impulsion PWM ($T_{\text{PWM}}$)

Les servomoteurs sont pilotés par un signal PWM de période $20\text{ ms}$ ($50\text{ Hz}$) dont la durée d'impulsion à l'état haut varie entre $T_{\min} = 544\ \mu\text{s}$ (pour $0^\circ$) et $T_{\max} = 2400\ \mu\text{s}$ (pour $180^\circ$). La sensibilité vaut :

$$a = \frac{T_{\max} - T_{\min}}{\theta_{\max} - \theta_{\min}} = \frac{2400 - 544}{180 - 0} = \frac{1856}{180} \approx 10,31\ \mu\text{s}/^\circ$$

L'équation de commande appliquée à chaque axe est donc :

$$T_{\text{PWM}}(\mu\text{s}) = 10,3 \times \theta + 544$$

Le résultat flottant (`DBL`) est ensuite converti en entier non signé 16 bits (`U16`, bloc *To Unsigned Word Integer*) attendu par `LINX Servo Set Pulse Width N Channels.vi`.

### 2. Interpolation linéaire multi-axes (Mode Automatique)

Pour relier $N_{\text{pos}}$ postures enregistrées, le programme calcule $N_{\text{segments}} = N_{\text{pos}} - 1$ trajets successifs (avec une sécurité empêchant toute erreur si $N_{\text{pos}} \le 1$).

Pour chaque segment $i \in [0, N_{\text{pos}} - 2]$ (boucle `For` externe), une boucle `For` interne génère $N = 50$ pas intermédiaires cadencés toutes les $20\text{ ms}$ (soit $1\text{ s}$ par segment) :

$$\theta(j) = \theta_{\text{départ}} + \left(\frac{\theta_{\text{arrivée}} - \theta_{\text{départ}}}{N - 1}\right) \times j \quad \text{pour } j \in [0, N - 1]$$

---

## Matrice de comportement des commandes

| Bouton `OK` (Enregistrer) | Interrupteur `Mode Auto` | Comportement du système |
| :---: | :---: | :--- |
| `False` | `False` | **Pilotage manuel libre :** les 4 curseurs commandent directement le bras toutes les $20\text{ ms}$. |
| `True` | `False` | **Acquisition d'une posture :** ajout d'une ligne dans le tableau 2D (action mécanique *Armement au relâchement / Latch When Released*). |
| `False` | `True` | **Exécution automatique cyclique :** parcours interpolé des postures de la ligne $0$ à $N_{\text{pos}} - 1$ en boucle. |
| `True` | `True` | **Ajout en fin de cycle :** ajoute la position actuelle des curseurs comme nouvelle étape finale avant le redémarrage du cycle. |

> **Remarque :** Lors du passage de `Mode Auto` de `True` vers `False` (ou lors de l'appui sur `Stop`), le bras achève la séquence d'interpolation en cours avant de rendre la main ou d'arrêter le VI.

---

## Protocole d'utilisation et de test

### Prérequis logiciels
* **LabVIEW** (développé sous LabVIEW 2026)
* **VIPM (VI Package Manager)** avec le package **Digilent LINX** installé
* Firmware LINX téléversé sur l'**Arduino Mega 2560** (*Tools $\rightarrow$ MakerHub $\rightarrow$ LINX $\rightarrow$ LINX Firmware Wizard*)

### Procédure de mise en œuvre
1. **Configuration avant lancement :**
   * Sélectionner le port série (`Serial Port`) correspondant à l'Arduino Mega 2560.
   * Vérifier que le bouton `OK` est configuré en *Armement au relâchement*.
   * S'assurer que l'interrupteur `Mode Automatique` est sur `False`.
2. **Validation du Mode Manuel :** Lancer le VI et déplacer chaque curseur individuellement (`Base`, `Épaule 1`, `Épaule 2`, `Pince`) pour vérifier le sens de rotation et l'absence de point dur.
3. **Acquisition de la trajectoire :** Positionner le bras sur la posture de départ $P_0\$ et cliquer sur `OK`. Répéter l'opération pour les points intermédiaires $P_1, P_2, \dots$ *(Conseil : ré-enregistrer $P_0\$ en dernière position pour obtenir un cycle fermé sans retour brusque).*
4. **Exécution Automatique :** Basculer `Mode Automatique` sur `True` pour observer le suivi fluide de la trajectoire, puis repasser sur `False` en fin de cycle avant de cliquer sur `Stop`.
