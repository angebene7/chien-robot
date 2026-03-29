# chien-robot
Participation à un projet de robot inspiré d’un chien.

# Projet chien robot

## Description du projet

Ce projet consiste à participer au développement d’un robot inspiré d’un chien capable de se déplacer de manière autonome.

## Objectifs du projet

- Étudier la locomotion robotique
- Comprendre la coordination des mouvements
- Explorer les principes de la robotique mobile

## Technologies et concepts étudiés

- Robotique
- Mécanique
- Contrôle de mouvement
- Systèmes embarqués

![655250791_1299385795624293_8733653378202103117_n](https://github.com/user-attachments/assets/ee3358e4-0716-4513-aee9-6190153b3c7e)
![655316503_1673920107360269_605507125501648919_n](https://github.com/user-attachments/assets/99a141fb-ec52-454e-bd24-fc6d3aa53132)
![658365051_1617778422791489_6325452311712644653_n](https://github.com/user-attachments/assets/48095e9c-7e21-4bad-b32a-f1889bd05762)
![655204051_2207073203439222_1887409964052543756_n](https://github.com/user-attachments/assets/a153fee3-85ab-4243-b20d-b35918807aaa)
![656937894_975152235024284_4789960961491048595_n](https://github.com/user-attachments/assets/0160b9a1-704d-4227-b75b-ed49d391ae5c)
![659028303_1930102697609924_5961751956431620460_n](https://github.com/user-attachments/assets/2995eefb-5e4a-42b0-85df-cedceaac319e)
![655266253_1433383771867195_7466504873397676900_n](https://github.com/user-attachments/assets/3257d96f-8dc9-4d96-8d14-e2e13040d5a3)

<img width="661" height="483" alt="image_2026-03-29_180745019" src="https://github.com/user-attachments/assets/b53195e6-82ae-44fc-98a9-060cd175cade" />

Modèle mathématique complet
Cinématique directe (de H vers P) :

xG = L1·cos(θ1), zG = L1·sin(θ1)
xC = xG + L2·cos(θ1+θ2), zC = zG + L2·sin(θ1+θ2)
xP = xC + L3·cos(θ1+θ2+θ3), zP = zC + L3·sin(θ1+θ2+θ3)

Cinématique inverse (de P vers θ1, θ2, θ3) — méthode en deux passes :

On soustrait la contribution de L3 pour trouver la position de C (en fixant l'angle du pied θ_foot).
On résout (H→C) comme une chaîne à 2 segments via la loi des cosinus : cos(θ2) = (d²-L1²-L2²)/(2·L1·L2).
θ1 se déduit par atan2 du vecteur H→C moins la contribution de θ2.
θ3 est l'angle résiduel pour atteindre l'orientation souhaitée du pied.


Explication des blocs clés
cinematiqueInverse() — c'est le cœur du programme. Elle reçoit la position cible (px, pz) et l'orientation souhaitée du pied theta_foot, puis :

Recule de L3 pour trouver la cheville C
Vérifie que C est atteignable (distance dans [|L1-L2|, L1+L2])
Calcule θ2 par la loi des cosinus — le signe négatif donne la configuration "genou vers l'avant"
Déduit θ1 par décomposition angulaire du vecteur H→C
Calcule θ3 comme angle résiduel pour respecter l'orientation du pied

polyZ_de_T() / poly_X_de_T() — les polynômes définissent la forme de la trajectoire. Pour un mouvement de marche typique, BZ1 négatif crée un soulèvement central (phase de vol) et BZ3 assure la redescente douce en fin de pas.
angleVersServo() — la convention 90 + angle_deg place 0° au centre du servo. À adapter si vos servos ont une mécanique inversée (il suffit de changer le signe).

<img width="655" height="200" alt="image_2026-03-29_181106083" src="https://github.com/user-attachments/assets/f38fc2ab-f33c-4c8f-9684-b0944428d317" />

```cpp
#include <Servo.h>
#include <math.h>

const int PIN_SERVO_HANCHE   = 9;
const int PIN_SERVO_GENOU    = 10;
const int PIN_SERVO_CHEVILLE = 11;

const float L1 = 80.0;
const float L2 = 70.0;
const float L3 = 40.0;

const float ANGLE_MIN = -90.0;
const float ANGLE_MAX =  90.0;
const float THETA_FOOT_DEG = -60.0;

#define MODE_TRAJECTOIRE 'B' 

const float COEF_A0 = -80.0;
const float COEF_A1 =  0.0;
const float COEF_A2 = -0.02;
const float COEF_A3 =  0.0;
const float X_DEBUT = -40.0;
const float X_FIN   =  40.0;
const int   NB_PAS_A = 80;

const float X_DEBUT_B = -40.0;
const float X_FIN_B   =  40.0;
const float BZ0 = -80.0;
const float BZ1 = -40.0;
const float BZ2 =  80.0;
const float BZ3 = -40.0;
const int   NB_PAS_B = 80;

const int DELAI_PAS_MS    = 20;
const int DELAI_RETOUR_MS = 800;

Servo servoHanche;
Servo servoGenou;
Servo servoCheville;

float toRad(float deg) { return deg * M_PI / 180.0; }
float toDeg(float rad) { return rad * 180.0 / M_PI; }

float clampAngle(float angle) {
  if (angle < ANGLE_MIN) return ANGLE_MIN;
  if (angle > ANGLE_MAX) return ANGLE_MAX;
  return angle;
}

int angleVersServo(float angle_deg) {
  int valeur = (int)(90.0 + angle_deg);
  return constrain(valeur, 0, 180);
}

float polyZ_de_X(float x) {
  return COEF_A0 + COEF_A1 * x + COEF_A2 * x * x + COEF_A3 * x * x * x;
}

float poly_X_de_T(float t) {
  return X_DEBUT_B + (X_FIN_B - X_DEBUT_B) * t;
}

float poly_Z_de_T(float t) {
  return BZ0 + BZ1 * t + BZ2 * t * t + BZ3 * t * t * t;
}

bool cinematiqueInverse(float px, float pz, float theta_foot, float &theta1, float &theta2, float &theta3) {
  float cx = px - L3 * cos(theta_foot);
  float cz = pz - L3 * sin(theta_foot);

  float d2 = cx * cx + cz * cz;
  float d  = sqrt(d2);

  if (d > (L1 + L2) || d < fabs(L1 - L2)) return false;

  float cos_theta2 = (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  cos_theta2 = constrain(cos_theta2, -1.0, 1.0);
  
  theta2 = -acos(cos_theta2);
  theta1 = atan2(cz, cx) - atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));
  theta3 = theta_foot - (theta1 + theta2);

  return true;
}

void commanderServos(float theta1_rad, float theta2_rad, float theta3_rad) {
  servoHanche.write(angleVersServo(clampAngle(toDeg(theta1_rad))));
  servoGenou.write(angleVersServo(clampAngle(toDeg(theta2_rad))));
  servoCheville.write(angleVersServo(clampAngle(toDeg(theta3_rad))));
}

bool executerPas(float px, float pz) {
  float t1, t2, t3;
  if (cinematiqueInverse(px, pz, toRad(THETA_FOOT_DEG), t1, t2, t3)) {
    commanderServos(t1, t2, t3);
    delay(DELAI_PAS_MS);
    return true;
  }
  return false;
}

void trajectoireA() {
  for (int i = 0; i <= NB_PAS_A; i++) {
    float x = X_DEBUT + (X_FIN - X_DEBUT) * ((float)i / NB_PAS_A);
    executerPas(x, polyZ_de_X(x));
  }
}

void trajectoireB() {
  for (int i = 0; i <= NB_PAS_B; i++) {
    float t = (float)i / NB_PAS_B;
    executerPas(poly_X_de_T(t), poly_Z_de_T(t));
  }
}

void setup() {
  Serial.begin(115200);
  servoHanche.attach(PIN_SERVO_HANCHE);
  servoGenou.attach(PIN_SERVO_GENOU);
  servoCheville.attach(PIN_SERVO_CHEVILLE);
  
  commanderServos(0, 0, 0); 
  delay(1000);
}

void loop() {
#if MODE_TRAJECTOIRE == 'A'
  trajectoireA();
#else
  trajectoireB();
#endif
  delay(DELAI_RETOUR_MS);
}

```
