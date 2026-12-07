/*
 * AEYO - Communication distante (Wi-Fi + MQTT)
 *
 * Rôle :
 *   - connexion au Wi-Fi en mode station
 *   - connexion à un broker MQTT
 *   - publication de la télémétrie (JSON) sur "aeyo/telemetry" toutes les 5 s
 *   - réception d'un nouveau seuil sur "aeyo/config/set" (sauvegardé en NVS)
 *
 * Toute la communication tourne dans sa propre tâche FreeRTOS : une coupure
 * Wi-Fi ou un broker absent ne bloque jamais la détection locale (LED + buzzer).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Interface fournie par aeyo.c (utilisée par wifi_mqtt.c)                     */
/* -------------------------------------------------------------------------- */

/* Dernière mesure partagée entre la tâche de détection et la tâche réseau */
typedef struct {
    int     tension_mv;   /* dernière tension mesurée sur le MQ-5 (mV) */
    bool    alarme;       /* true = ALARME, false = NORMAL */
    int32_t seuil_mv;     /* seuil d'alarme courant (mV) */
} aeyo_donnees_t;

/* Copie la dernière mesure (protégée par mutex). Renvoie false si aucune
 * mesure n'est encore disponible. */
bool aeyo_lire_donnees(aeyo_donnees_t *out);

/* Modifie le seuil : écriture en NVS + commit + mise à jour en RAM */
void sauvegarder_seuil(int nouveau_seuil);

/* -------------------------------------------------------------------------- */
/* Interface fournie par wifi_mqtt.c (utilisée par aeyo.c)                     */
/* -------------------------------------------------------------------------- */

/* Crée la tâche FreeRTOS de communication (Wi-Fi puis MQTT).
 * À appeler après l'initialisation de la NVS. */
void wifi_mqtt_demarrer(void);

#ifdef __cplusplus
}
#endif
