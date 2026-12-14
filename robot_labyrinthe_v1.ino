// ============================================================
// ROBOT DE LABYRINTHE : suivi du mur droit + centrage
// Carte : Maker Nano (ATmega328P)
// Capteurs : 3 x VL6180X (infrarouge, temps de vol) sur I2C
// Moteurs : 2 x FS90R (servos a rotation continue)
// ============================================================
#include <Wire.h>      // bus I2C (A4 = SDA, A5 = SCL)
#include <Servo.h>     // commande des servomoteurs
#include <VL6180X.h>   // bibliotheque Pololu des capteurs

// ---------- BROCHES ----------
// Broches CE : permettent d'allumer les capteurs un par un
const int CE_GAUCHE = 3;
const int CE_AVANT = 4;
const int CE_DROITE = 5;
// Broches de signal des servomoteurs
const int SERVO_GAUCHE = 9;
const int SERVO_DROIT = 10;

// ---------- ADRESSES I2C ----------
// Tous les capteurs demarrent a 0x29 : on leur donne une adresse unique
const uint8_t ADR_GAUCHE = 0x30;
const uint8_t ADR_AVANT = 0x31;
const uint8_t ADR_DROITE = 0x32;

// ---------- SEUILS (en millimetres) ----------
const int MUR_AVANT = 90;    // en dessous : mur devant
const int OUVERTURE = 120;   // au dessus : ouverture laterale

// ---------- REGLAGE DU CENTRAGE ----------
const int GAIN = 2;              // force de la correction
const int MAX_CORRECTION = 80;   // plafond de la correction (en microsecondes)

// ---------- CONSIGNES DES SERVOS (microsecondes) ----------
// 1500 = arret ; > 1500 et < 1500 = sens de rotation opposes
const int STOP_GAUCHE = 1500;
const int STOP_DROIT = 1500;
const int AV_GAUCHE   = 1700;    // marche avant
const int AV_DROIT    = 1700;

// ---------- DUREES DES MANOEUVRES (millisecondes) ----------
const int TEMPS_VIRAGE    = 350;   // virage de 90 degres (a calibrer)
const int TEMPS_DEMI_TOUR = 700;   // demi-tour (a calibrer)

// ---------- OBJETS ----------
VL6180X capteurGauche;
VL6180X capteurAvant;
VL6180X capteurDroite;
Servo moteurGauche;
Servo moteurDroit;

// Coupe un capteur : on force la broche CE a LOW
void desactiver(int broche) {
  pinMode(broche, OUTPUT);
  digitalWrite(broche, LOW);
}

// Allume un capteur : on met la broche en entree (haute impedance).
// Le module Pololu la remonte tout seul a ~2,8 V. Ne jamais envoyer 5 V.
void activer(int broche) {
  pinMode(broche, INPUT);
}

// Reveille un capteur, l'initialise et lui donne sa nouvelle adresse
void initialiserCapteur(VL6180X &capteur, int brocheCE, uint8_t adresse) {
  activer(brocheCE);
  delay(10);
  capteur.init();
  capteur.configureDefault();
  capteur.setAddress(adresse);
  delay(10);
}

// Mise en route complete : capteurs puis moteurs
void initialiser() {
  // 1) On eteint les trois capteurs pour eviter le conflit d'adresse
  desactiver(CE_GAUCHE);
  desactiver(CE_AVANT);
  desactiver(CE_DROITE);
  delay(10);

    Wire.begin();   // demarre le bus I2C

    // 2) On les reveille UN PAR UN, chacun recoit son adresse
    initialiserCapteur(capteurGauche, CE_GAUCHE, ADR_GAUCHE);
    initialiserCapteur(capteurAvant, CE_AVANT, ADR_AVANT);
    initialiserCapteur(capteurDroite, CE_DROITE, ADR_DROITE);

    // 3) Moteurs : on les branche puis on les arrete
    moteurGauche.attach(SERVO_GAUCHE);
    moteurDroit.attach(SERVO_DROIT);
    stopRobot();
}

// ---------- MOUVEMENTS ----------
void stopRobot() {            // les deux roues s'arretent
  moteurGauche.writeMicroseconds(STOP_GAUCHE);
  moteurDroit.writeMicroseconds(STOP_DROIT);
}

void avancer() {              // les deux roues avancent a la meme vitesse
  moteurGauche.writeMicroseconds(AV_GAUCHE);
  moteurDroit.writeMicroseconds(AV_DROIT);
}

// Avance en restant au milieu du couloir
void centrer(int distanceGauche, int distanceDroite) {
  // erreur > 0 : on est trop pres du mur de droite
  int erreur = distanceGauche - distanceDroite;
  int correction = erreur * GAIN;
  // on limite la correction pour eviter les embardees
  correction = constrain(correction, -MAX_CORRECTION, MAX_CORRECTION);

    // roue gauche ralentie, roue droite acceleree : le robot tourne a gauche
    // (si le robot s'approche du mur au lieu de s'en eloigner, inverser les signes)
    moteurGauche.writeMicroseconds(AV_GAUCHE - correction);
    moteurDroit.writeMicroseconds(AV_DROIT + correction);
}

// Rotation sur place : une roue avance, l'autre recule
void tournerDroite() {
  moteurGauche.writeMicroseconds(1700);   // gauche avance
  moteurDroit.writeMicroseconds(1300);    // droite recule
  delay(TEMPS_VIRAGE);
  stopRobot();
  delay(100);                             // courte pause de stabilisation
}

void tournerGauche() {
  moteurGauche.writeMicroseconds(1300);
  moteurDroit.writeMicroseconds(1700);
  delay(TEMPS_VIRAGE);
  stopRobot();
  delay(100);
}

void demiTour() {
  moteurGauche.writeMicroseconds(1700);
  moteurDroit.writeMicroseconds(1300);
  delay(TEMPS_DEMI_TOUR);
  stopRobot();
  delay(100);
}

// ---------- PROGRAMME PRINCIPAL ----------
void setup() {
  initialiser();
}

void loop() {
  // 1) PERCEVOIR : trois mesures en millimetres

     int gauche = capteurGauche.readRangeSingleMillimeters();
     int avant = capteurAvant.readRangeSingleMillimeters();
     int droite = capteurDroite.readRangeSingleMillimeters();

     // 2) DECIDER puis 3) AGIR, par ordre de priorite
     if (droite > OUVERTURE) {
       tournerDroite();               // ouverture a droite : regle du mur droit
     }
     else if (avant > MUR_AVANT) {
       centrer(gauche, droite);       // voie libre : on avance en se centrant
     }
     else if (gauche > OUVERTURE) {
       tournerGauche();               // mur devant, passage a gauche
     }
     else {
       demiTour();                    // impasse
     }
 }
