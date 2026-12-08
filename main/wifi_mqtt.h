/*
 * AEYO - Communication distante (Wi-Fi + MQTT)
 *
 * Rôle :
 *   - connexion au Wi-Fi en mode station
 *   - connexion à un broker MQTT
 *   - publication de la télémétrie (JSON) sur "aeyo/telemetry" toutes les 5 s
 *     (gaz + température et humidité du DHT11)
 *   - réception d'un nouveau seuil sur "aeyo/config/set" (sauvegardé en NVS)
 *   - réception d'un nom d'image sur "aeyo/image/run" (envoyé à la tâche YOLO)
 *   - publication des 10 dernières mesures sur "aeyo/history" (action IA)
 *   - publication du résultat de chaque analyse sur "aeyo/image/result"
 *   - signal "IP obtenue" pour les autres tâches réseau (wifi_mqtt_attendre_ip)
 *
 * Toute la communication tourne dans sa propre tâche FreeRTOS : une coupure
 * Wi-Fi ou un broker absent ne bloque jamais la détection locale (LED + buzzer).
 *
 * Ce fichier sert aussi d'interface commune entre aeyo.c, wifi_mqtt.c,
 * yolo_service.cpp et alexa_service.c (fonctions fournies par aeyo.c).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Interface fournie par aeyo.c                                                */
/* -------------------------------------------------------------------------- */

/* Dernière mesure partagée entre la tâche de détection et les autres tâches */
typedef struct {
    int     tension_mv;   /* dernière tension mesurée sur le MQ-5 (mV) */
    bool    alarme;       /* true = ALARME, false = NORMAL */
    int32_t seuil_mv;     /* seuil d'alarme courant (mV) */
    float   temp_c;       /* température DHT11 (°C) : dernière valeur valide, 0.0 si aucune */
    float   hum_pct;      /* humidité DHT11 (%) : dernière valeur valide, 0.0 si aucune */
    bool    dht_valide;   /* true dès qu'une lecture du DHT11 a réussi */
} aeyo_donnees_t;

/* Une entrée de l'historique circulaire des mesures */
typedef struct {
    uint32_t horodatage_s; /* secondes depuis le démarrage */
    int      tension_mv;   /* tension mesurée (mV) */
    bool     alarme;       /* état au moment de la mesure */
} aeyo_mesure_t;

#define AEYO_HISTORIQUE_TAILLE  10   /* nombre de mesures conservées */

/* Copie la dernière mesure (protégée par mutex). Renvoie false si aucune
 * mesure n'est encore disponible. */
bool aeyo_lire_donnees(aeyo_donnees_t *out);

/* Copie l'historique, de la plus ancienne à la plus récente mesure.
 * Renvoie le nombre de mesures copiées (0 à max). */
int aeyo_lire_historique(aeyo_mesure_t *out, int max);

/* Modifie le seuil : écriture en NVS + commit + mise à jour en RAM */
void sauvegarder_seuil(int nouveau_seuil);

/* Acquitte l'alarme en cours : coupe le buzzer, la LED rouge reste allumée.
 * Renvoie false s'il n'y a aucune alarme à acquitter. */
bool aeyo_acquitter_alarme(void);

/* Auto-test : fait clignoter les LED rouge et verte "nb" fois, puis remet
 * les LED dans l'état correspondant à la situation gaz actuelle. */
void aeyo_auto_test_leds(int nb);

/* Mode test (commande Alexa "allume / éteins mode test") : tant qu'il est
 * actif, la LED rouge reste allumée quel que soit l'état du gaz.
 * Le buzzer et la détection ne sont pas modifiés. */
void aeyo_definir_mode_test(bool actif);
bool aeyo_mode_test_actif(void);

/* -------------------------------------------------------------------------- */
/* Interface fournie par wifi_mqtt.c                                           */
/* -------------------------------------------------------------------------- */

/* Crée la tâche FreeRTOS de communication (Wi-Fi puis MQTT).
 * À appeler après l'initialisation de la NVS. */
void wifi_mqtt_demarrer(void);

#define WIFI_ATTENTE_INFINIE  UINT32_MAX   /* délai "sans limite" pour l'attente ci-dessous */

/* Bloque la tâche appelante jusqu'à ce que le Wi-Fi ait une adresse IP
 * (ou jusqu'à delai_ms). Renvoie true si l'IP est disponible.
 * Utilisable depuis n'importe quelle tâche, après wifi_mqtt_demarrer(). */
bool wifi_mqtt_attendre_ip(uint32_t delai_ms);

/* Publie un message texte sur un topic. Renvoie false si MQTT n'est pas
 * connecté ou si la publication échoue. */
bool wifi_mqtt_publier(const char *topic, const char *message);

/* Publie les 10 dernières mesures (JSON) sur "aeyo/history" */
bool wifi_mqtt_publier_historique(void);

#ifdef __cplusplus
}
#endif
