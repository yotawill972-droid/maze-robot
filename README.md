# Robot autonome de labyrinthe

Projet multidisciplinaire de robotique, UniLaSalle Amiens (I3 PARA FISE, 2026-2027), réalisé en binôme.

## Objectif
Boucler de façon autonome un labyrinthe fermé, sans entrée ni sortie distincte, le plus vite possible.

## Matériel
- Carte Maker Nano (ATmega328P, compatible Arduino Nano)
- 3 capteurs de distance infrarouges Pololu VL6180X (gauche, avant, droite), bus I2C partagé, adresses 0x30/0x31/0x32
- 2 servomoteurs à rotation continue FEETECH FS90R
- Batterie externe 5 V, châssis et support capteurs imprimé en 3D

## Logiciel
- C++ (Arduino IDE), bibliothèques Wire, Servo, VL6180X
- Navigation : suivi du mur droit + centrage dans les couloirs
- Seuils : mur avant 90 mm, ouverture latérale 120 mm

## Résultats mesurés
- 3 tours complets en autonomie totale
- Temps : 60 s → 35 s → **32 s** (environ 47 % d'amélioration par réglages successifs, un paramètre à la fois)

## Vidéo
https://youtu.be/T4UxGMlDskQ

## Perspectives
Correcteur PID, gyroscope/encodeurs, calibration fine des servomoteurs.
