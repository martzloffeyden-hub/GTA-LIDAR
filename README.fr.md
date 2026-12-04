> English version: [README.md](README.md)

# LiDAR V — simulateur de capteurs LiDAR réels pour GTA V

> **La recherche derrière le mod :** le modèle de capteur, les preuves de collision et les bancs d'essai hors ligne sont dans [RAGE-LiDAR-Lab](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab), chaque chiffre avec sa fixture et son test.

Le mod reproduit le **fonctionnement physique** des LiDAR : motif de balayage réel de chaque capteur, bilan de liaison
(1/R², réflectivité proche infrarouge par matériau, incidence, reflets spéculaires, rétroréflexion), seuil de détection
bruité par le soleil, atténuation atmosphérique, retours parasites de la pluie, de la neige, du brouillard et des
projections d'eau, pixels mixtes aux bords, fusion d'échos, modes de retour, bruit et quantification de distance,
intensité calibrée 8 bits, distorsion de mouvement, Doppler FMCW. Les nuages sont rendus par le GPU directement dans
l'image du jeu et s'exportent dans les formats des vrais pilotes (PCD, PLY, trajectoire TUM).

## Commandes

| Touche | Action |
|---|---|
| Ctrl+Alt+I | Capteur on/off |
| Ctrl+Alt+O | Menu (capteur, affichage, couleurs, mode de retour, rémanence, effets, enregistrement, scanner terrestre) |
| Ctrl+Alt+U | Capture instantanée du nuage visible (PLY) |

Au volant, le capteur est posé sur le toit (petit cylindre visible). À pied : capteur dorsal pour les modèles rotatifs,
tenu à la main (visée caméra) pour le Livox et le FMCW.

## Capteurs

| Modèle | Ce qui est reproduit |
|---|---|
| Velodyne VLP-16 | 16 lasers ±15°, ordre de tir entrelacé réel, cycle 55,296 µs (289 352 tirs/s), 0,2° à 10 Hz, double retour |
| Velodyne HDL-32E | 32 lasers −30,67/+10,67°, 1,152 µs entre tirs, double retour |
| Velodyne HDL-64E S2 | 64 lasers en deux blocs, corrections azimutales par laser (type KITTI), 50 m chaussée / 120 m voitures |
| Ouster OS1-128 Rev 7 | 128 canaux ±22,5°, colonnes décalées, 865 nm, 90 m @ 10 % sous 100 klx |
| Livox Mid-40 | Rosace de prismes de Risley non répétitive : couverture 18/68/94 % à 0,1/0,5/1 s (fiche : 20/68/93 %) |
| FMCW 4D 1550 nm | Vitesse radiale par point (couleur Doppler), détection cohérente insensible au soleil |
| Scanner terrestre | Dôme 360° × 145° sur trépied, précision millimétrique, export PLY automatique |

Portées calées sur les fiches techniques (vérifiées par le banc d'essai) : la loi 1/R² donne exactement
Livox 90 m @ 10 % → 127 m @ 20 % et 254 m @ 80 % (fiche 130 / 260 m).

## Ce que l'on voit (et pourquoi)

- **Voitures noires presque invisibles** de biais, sauf le reflet du vernis de face (peinture GTA → réflectivité NIR).
- **Plaques et panneaux** saturés (intensité > 100) avec un **halo** autour (blooming des rétroréflecteurs).
- **Vitres traversées** : le faisceau passe et touche l'intérieur ; reflet seulement de face. Le feuillage et les grillages laissent passer une partie du faisceau.
- **Pluie** : chaussée mouillée qui devient miroir (trous dans le nuage devant la voiture), gouttes détectées près du capteur, gerbes d'eau derrière les roues.
- **Brouillard** : portée qui s'effondre et « mur » de faux points autour du capteur. **Neige** : flocons, sol enneigé très brillant à 905 nm mais sombre à 1550 nm.
- **Soleil** : portée réduite en plein jour, faux points en visant le soleil. La nuit, le LiDAR voit plus loin.
- **Eau** : la mer absorbe le proche infrarouge, presque aucun retour sauf à la verticale.
- **Bords d'objets** : points « fantômes » entre avant-plan et fond (empreinte du faisceau).
- **Sans compensation de mouvement** : chaque tour est recalé sur la pose de fin, comme un pilote sans IMU (murs dédoublés en roulant).

## Exports (dossier `scripts\LidarV\Captures`)

- `capture_*.ply` : nuage visible, repère monde recentré (x est, y nord, z haut).
- Enregistrement : `balayages\*.pcd` (repère capteur au tir : x y z intensity ring time return kind), `trajectoire_tum.txt`, `carte_monde.ply`.
- À ouvrir dans CloudCompare, Open3D, PCL/ROS, ou la visionneuse en ligne https://martzloffeyden-hub.github.io/GTA-LIDAR/ (glisser un .ply).

## Performances (mesurées en jeu)

Chaque tir est une vraie sonde de collision du moteur RAGE. Mesures faites par le banc en jeu :
- la réserve de sondes asynchrones de GTA est plafonnée à **10 sondes par image** : inutilisable pour un LiDAR ;
- une sonde synchrone coûte **20 à 40 µs** en ville et **60 à 130 µs** en zone boisée ; le type « feuillage » de GTA double ce coût.

Le mod utilise donc des sondes synchrones sans le feuillage GTA (haies et arbres restent vus par la collision de la
carte), une seule traversée de vitre ou de feuillage, et ajuste le nombre de tirs chaque image pour rester sous
`BudgetMs` (4 ms par défaut, réglable dans le menu : 2/4/8/16 ms). Ordre de grandeur : quelques milliers de tirs par
seconde, contre 300 000 pour un VLP-16 réel. Le mod tire sur la **vraie grille** du capteur (mêmes canaux, mêmes
azimuts, échantillonnage stratifié) : la couverture se complète avec la rémanence (2 s par défaut) ou en mode
cartographie. Pendant une station terrestre, le budget monte à 20 ms (le joueur attend). Rendu GPU : < 0,5 ms.

Option `Feuillage détaillé (coûteux)` dans le menu, ou `FlagsSondes = 475` dans l'INI, pour ajouter les volumes de
végétation de GTA.

## Installation, test, retour arrière

- `scripts\build.ps1 -GameDir <dossier GTA V>` : compile le cœur C++ (g++) et le script C# sans aucun avertissement, lance 53 tests physiques et 10 tests de rendu GPU.
- `scripts\install.ps1 -GameDir <dossier GTA V>` : copie `LidarV.dll`, `LidarV.ini`, `LidarV\LidarCore.native` (aucun fichier du jeu modifié).
- `scripts\uninstall.ps1 -GameDir <dossier GTA V>` : retire le mod (les captures sont déplacées dans `captures_saved`, jamais supprimées).
- `[TestAuto] Actif = true` dans `LidarV.ini` : banc d'essai en jeu (18 étapes, une capture d'écran par étape dans `scripts\LidarV\TestAuto`).

## Crédits

Conçu, dirigé et testé en jeu par **martzloffeyden-hub**. Code, modèle de capteur, bancs d'essai, figures et documentation
écrits avec **Claude** (Anthropic) dans Claude Code, en binôme de programmation IA.
