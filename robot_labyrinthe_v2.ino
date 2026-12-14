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

Annexe B – Programme de navigation, version 2 optimisée
Les ajouts de la version 2 sont repérés par [V2] et les optimisations des virages et du centrage par [OPT]
dans les commentaires.
 // ============================================================
 // ROBOT DE LABYRINTHE - VERSION 2 OPTIMISEE (non testee)
 // Suivi du mur droit + centrage + memoire de cycle
 // [V2] : ajouts de la version 2 (lecture securisee, garde-fou, memoire)
 // [OPT] : optimisations des virages et du centrage
 // ============================================================
 #include <Wire.h>
 #include <Servo.h>
 #include <VL6180X.h>

 // ---------- BROCHES ET ADRESSES (identiques a la version 1) ----------
 const int CE_GAUCHE = 3, CE_AVANT = 4, CE_DROITE = 5;
 const int SERVO_GAUCHE = 9, SERVO_DROIT = 10;
 const uint8_t ADR_GAUCHE = 0x30, ADR_AVANT = 0x31, ADR_DROITE = 0x32;

 // ---------- SEUILS (millimetres) ----------
 const int MUR_AVANT     = 90;   // en dessous : mur devant
 const int OUVERTURE     = 120; // au dessus : ouverture laterale
 const int DIST_CIBLE    = 60;   // [OPT] distance visee au mur droit quand il est seul (a mesurer)
 const int SEUIL_CONTACT = 25;   // [V2] distance avant comptee comme quasi-contact

 // ---------- CENTRAGE ----------
 const int GAIN = 2;             // force de la correction
 const int MAX_CORRECTION = 80; // plafond de la correction (us)

 // ---------- CONSIGNES DES SERVOS (microsecondes) ----------
 const int STOP_GAUCHE = 1500, STOP_DROIT = 1500; // neutre, a calibrer servo par servo
 const int AV_GAUCHE   = 1700, AV_DROIT   = 1700; // marche avant dans notre montage
 const int AR_GAUCHE   = 1300, AR_DROIT   = 1300; // sens inverse

 // ---------- DUREES (millisecondes) ----------
 const int TEMPS_VIRAGE     = 350; // pivot de 90 degres (a calibrer)
 const int TEMPS_DEMI_TOUR = 700; // pivot de 180 degres (a calibrer)
 const int TEMPS_APPROCHE   = 150; // [OPT] avance avant de pivoter vers une ouverture
 const int TEMPS_DEGAGEMENT = 250; // [OPT] avance apres un virage pour entrer dans le couloir

 // ---------- [V2] MEMOIRE DE CYCLE ----------
 const int MAX_ROTATIONS = 3;    // rotations d'affilee avant de chercher un mur
 const int TAILLE_JOURNAL = 36; // evenements gardes en memoire
 const int PERIODE_MAX    = 10; // plus long cycle recherche
 const int MAX_ECARTS     = 3;   // virages inattendus avant d'oublier le cycle

 char journal[TAILLE_JOURNAL];  // 'D' droite, 'G' gauche, 'U' demi-tour
 int nbEvt = 0;                 // nombre total d'evenements
 int periode = 0;               // longueur du cycle ; 0 = cycle inconnu
 int indexVerrou = 0;           // numero d'evenement au moment du verrouillage
 int ecarts = 0;                // virages inattendus consecutifs
 int nbTours = 0;               // tours termines depuis le verrouillage
 unsigned long debutTour = 0;   // heure (ms) de debut du tour en cours
 int rotationsConsecutives = 0; // rotations faites sans avancer
 int nbQuasiContacts = 0;       // chocs probables
 bool procheAvant = false;      // etat precedent, pour ne compter qu'une fois
 int derniereG = 255, derniereA = 255, derniereD = 255; // dernieres mesures valides

// ---------- OBJETS ----------
VL6180X capteurGauche, capteurAvant, capteurDroite;
Servo moteurGauche, moteurDroit;

// ---------- CAPTEURS ----------
void desactiver(int broche) { pinMode(broche, OUTPUT); digitalWrite(broche, LOW); }
void activer(int broche)    { pinMode(broche, INPUT); } // haute impedance, jamais 5 V

void initialiserCapteur(VL6180X &capteur, int brocheCE, uint8_t adresse) {
  activer(brocheCE);
  delay(10);
  capteur.init();
  capteur.configureDefault();
  capteur.setAddress(adresse);
  capteur.setTimeout(100);      // [V2] une lecture bloquee ne gele plus le robot
  delay(10);
}

// [V2] Lit un capteur ; si la lecture a expire, on garde la derniere valeur valide
int mesurer(VL6180X &capteur, int &derniere) {
  int d = capteur.readRangeSingleMillimeters();
  if (!capteur.timeoutOccurred()) derniere = d;
  return derniere;
}

// ---------- MOUVEMENTS ----------
void stopRobot() {
  moteurGauche.writeMicroseconds(STOP_GAUCHE);
  moteurDroit.writeMicroseconds(STOP_DROIT);
}

void avancer() {
  rotationsConsecutives = 0;    // [V2] le robot avance : le compteur repart de zero
  moteurGauche.writeMicroseconds(AV_GAUCHE);
  moteurDroit.writeMicroseconds(AV_DROIT);
}

// [OPT] Avance pendant une duree sans remettre le compteur de rotations a zero
void avancerPendant(int duree) {
  moteurGauche.writeMicroseconds(AV_GAUCHE);
  moteurDroit.writeMicroseconds(AV_DROIT);
  delay(duree);
}

// [OPT] Pivot sur place, sans arret ni pause de 100 ms apres la rotation
void pivoter(int consigneGauche, int consigneDroite, int duree) {
  moteurGauche.writeMicroseconds(consigneGauche);
  moteurDroit.writeMicroseconds(consigneDroite);
  delay(duree);
}

// Avance en restant au milieu du couloir
void centrer(int distanceGauche, int distanceDroite) {
  rotationsConsecutives = 0;    // [V2]
  int erreur;
  if (distanceGauche <= OUVERTURE) {
    erreur = distanceGauche - distanceDroite;    // deux murs visibles : on se centre
  } else {
    erreur = 2 * (DIST_CIBLE - distanceDroite); // [OPT] mur droit seul : on le longe
  }
  // erreur > 0 : trop pres du mur droit, le robot corrige vers la gauche
  int correction = constrain(erreur * GAIN, -MAX_CORRECTION, MAX_CORRECTION);
  moteurGauche.writeMicroseconds(AV_GAUCHE - correction);
  moteurDroit.writeMicroseconds(AV_DROIT + correction);
}

// ---------- [V2] MEMOIRE DE CYCLE ----------
// Renvoie le k-ieme evenement le plus recent (k = 0 : le dernier), ou 0 s'il n'existe pas
char evtRecent(int k) {
  int i = nbEvt - 1 - k;
  if (i < 0) return 0;
  return journal[i % TAILLE_JOURNAL];
}

// Vrai si les p derniers evenements ne sont pas tous identiques
bool motifVarie(int p) {
  for (int k = 1; k < p; k++) if (evtRecent(k) != evtRecent(0)) return true;
  return false;

}

// Plus petite periode p telle que les 3 derniers blocs de p evenements sont identiques
int chercherPeriode() {
  for (int p = 2; p <= PERIODE_MAX; p++) {
    if (nbEvt < 3 * p) break;
    if (!motifVarie(p)) continue;
    bool ok = true;
    for (int k = 0; k < p && ok; k++) {
      if (evtRecent(k) != evtRecent(k + p)) ok = false;
      if (evtRecent(k) != evtRecent(k + 2 * p)) ok = false;
    }
    if (ok) return p;
  }
  return 0;
}

// Appelee apres chaque virage : note l'evenement et met a jour le cycle
void enregistrer(char symbole) {
  rotationsConsecutives++;
  if (periode > 0) {
    char prevu = evtRecent(periode - 1);
    if (symbole == prevu) ecarts = 0; else ecarts++;
  }
  journal[nbEvt % TAILLE_JOURNAL] = symbole;
  nbEvt++;
  Serial.print("Evenement "); Serial.println(symbole);

    if (periode > 0) {
      if (ecarts >= MAX_ECARTS) {
        periode = 0; ecarts = 0;
        Serial.println("Cycle perdu");
      } else if ((nbEvt - indexVerrou) % periode == 0) {
        nbTours++;
        unsigned long maintenant = millis();
        Serial.print("Tour "); Serial.print(nbTours);
        Serial.print(" : "); Serial.print((maintenant - debutTour) / 1000.0);
        Serial.println(" s");
        debutTour = maintenant;
      }
    } else {
      int p = chercherPeriode();
      if (p > 0) {
        periode = p; indexVerrou = nbEvt; ecarts = 0;
        debutTour = millis(); nbTours = 0;
        Serial.print("Cycle trouve, periode = "); Serial.println(p);
      }
    }
}

// [V2] Compte un quasi-contact une seule fois, a l'arrivee pres du mur
void compterQuasiContact(int avant) {
  bool proche = (avant < SEUIL_CONTACT);
  if (proche && !procheAvant) {
    nbQuasiContacts++;
    Serial.print("Quasi-contact n"); Serial.println(nbQuasiContacts);
  }
  procheAvant = proche;
}

// ---------- VIRAGES ----------
void tournerDroite(bool approche) {
  if (approche) avancerPendant(TEMPS_APPROCHE);    // [OPT] les roues arrivent au niveau de l'ouverture
  pivoter(AV_GAUCHE, AR_DROIT, TEMPS_VIRAGE);
  enregistrer('D');
  avancerPendant(TEMPS_DEGAGEMENT);                // [OPT] le robot entre dans le nouveau couloir
}

void tournerGauche() {
  pivoter(AR_GAUCHE, AV_DROIT, TEMPS_VIRAGE);
  enregistrer('G');
  avancerPendant(TEMPS_DEGAGEMENT);                // [OPT]
}

void demiTour() {
  pivoter(AV_GAUCHE, AR_DROIT, TEMPS_DEMI_TOUR);
  enregistrer('U');
}

 // ---------- PROGRAMME PRINCIPAL ----------
 void setup() {
   Serial.begin(9600);
   desactiver(CE_GAUCHE); desactiver(CE_AVANT); desactiver(CE_DROITE);
   delay(10);
   Wire.begin();
   initialiserCapteur(capteurGauche, CE_GAUCHE, ADR_GAUCHE);
   initialiserCapteur(capteurAvant, CE_AVANT, ADR_AVANT);
   initialiserCapteur(capteurDroite, CE_DROITE, ADR_DROITE);
   moteurGauche.attach(SERVO_GAUCHE);
   moteurDroit.attach(SERVO_DROIT);
   stopRobot();
   Serial.println("Version 2 optimisee prete");
 }
