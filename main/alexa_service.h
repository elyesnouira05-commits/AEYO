/*
 * AEYO - Service Alexa (SinricPro, via Wi-Fi, sans matériel supplémentaire)
 *
 * Architecture :
 *   Echo Dot  <->  cloud Amazon Alexa  <->  skill "Sinric Pro"  <->  serveur
 *   SinricPro (ws.sinric.pro:443)  <->  WebSocket TLS ouvert PAR l'ESP32
 *   -> aucun serveur web public, aucun port à ouvrir sur la box
 *
 * Trois appareils virtuels SinricPro (le plan gratuit en autorise 3) :
 *   - "Mode test"   (Switch / Interrupteur)
 *       "Alexa, allume mode test" -> LED rouge allumée en permanence
 *       "Alexa, éteins mode test" -> retour à l'affichage normal
 *   - "Capteur gaz" (Temperature Sensor / Capteur de température)
 *       reçoit la tension du MQ-5 divisée par 100 (950 mV -> 9,5)
 *       "Alexa, quelle est la température de capteur gaz ?" -> "9,5 degrés"
 *   - "Alarme gaz"  (Contact Sensor / Capteur de contact)
 *       ALARME = "ouvert", NORMAL = "fermé"
 *       -> déclencheur d'une routine Alexa : "Attention, fuite de gaz !"
 *
 * Tout tourne dans une tâche FreeRTOS séparée : une coupure Internet ou un
 * serveur SinricPro absent ne bloque jamais la boucle de sécurité (aeyo.c).
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Crée la tâche Alexa. Elle attend elle-même que le Wi-Fi (lancé par
 * wifi_mqtt_demarrer) ait une adresse IP avant de se connecter à SinricPro.
 * À appeler après wifi_mqtt_demarrer(). */
void alexa_service_demarrer(void);

#ifdef __cplusplus
}
#endif
