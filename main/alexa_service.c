/*
 * AEYO - Service Alexa (SinricPro)
 *
 * Fonctionnement :
 *   1. la tâche "alexa" attend que le Wi-Fi (géré par wifi_mqtt.c) ait une IP :
 *      elle se bloque sur l'event group de wifi_mqtt.c (wifi_mqtt_attendre_ip),
 *      sans jamais interroger esp_netif elle-même
 *   2. elle initialise SinricPro et déclare 3 appareils virtuels :
 *        - "Mode test"   : interrupteur  -> commande la LED rouge (aeyo.c)
 *        - "Capteur gaz" : capteur de température -> vraie température et
 *                          humidité du DHT11 (lues par aeyo.c)
 *        - "Alarme gaz"  : capteur de contact -> ouvert = ALARME
 *   3. le composant SinricPro ouvre un WebSocket TLS vers ws.sinric.pro et
 *      se reconnecte tout seul en cas de coupure
 *   4. toutes les 5 s, la tâche lit la dernière mesure (aeyo_lire_donnees,
 *      protégée par mutex) et envoie à SinricPro ce qui a changé
 *
 * Limites imposées par SinricPro (rate limiter du composant) :
 *   - capteurs (température, contact) : 1 événement par minute au maximum
 *     -> la valeur lue par Alexa a jusqu'à 60 s de retard
 *     -> un changement d'état refusé est renvoyé au passage suivant
 *   - interrupteur : 1 événement par seconde
 *
 * Température : c'est la vraie valeur du DHT11. Si le DHT11 échoue, aeyo.c
 * garde la dernière valeur valide (0.0 tant qu'aucune lecture n'a réussi).
 * La tension du gaz n'est plus envoyée à Alexa : l'état du gaz reste
 * disponible par l'appareil "Alarme gaz" (ouvert = ALARME).
 *
 * Les callbacks Alexa (ex. "allume mode test") sont exécutés dans la tâche
 * WebSocket du composant SinricPro : ils doivent rester très courts.
 *
 * APIs utilisées : sinricpro.h + sinricpro_switch.h + sinricpro_temperature_sensor.h
 *                  + sinricpro_contact_sensor.h (composant géré "sinricpro/esp-idf"),
 *                  esp_event.h, esp_timer.h, wifi_mqtt.h (attente de l'IP)
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "sinricpro.h"
#include "sinricpro_switch.h"
#include "sinricpro_temperature_sensor.h"
#include "sinricpro_contact_sensor.h"
#include "alexa_service.h"
#include "wifi_mqtt.h"

static const char *TAG = "AEYO_ALEXA";

/* ---------- Paramètres à adapter (portail https://portal.sinric.pro) ---------- */
/* Menu "Credentials" : clé et secret de l'application */
#define SINRIC_APP_KEY       "de4b0ec6-181b-471e-a936-c5c843fa81bd"        /* ex. "de0bxxxx-1x3x-4x3x-ax2x-5dabxxxxxxxx" */
#define SINRIC_APP_SECRET    "7c1d708a-e3bb-4c3a-b0cc-dfeddd53f430-8947efaa-c5e2-4acb-9b9b-88c8b2eb823a"     /* ex. "5f36xxxx-x3x7-4x3x-xexe-e86724a9xxxx-4c4axxxx-..." */
/* Menu "Devices" : identifiant (Device Id, 24 caractères) de chaque appareil */
#define ID_MODE_TEST         "6b16fe909ea140585cdbd7c9"    /* type "Switch", nom "Mode test" */
#define ID_CAPTEUR_GAZ       "6b16fee27d04ce9fd6811475"    /* type "Temperature Sensor", nom "Capteur gaz" */
#define ID_ALARME_GAZ        "6b16ff537d04ce9fd6811570" /* type "Contact Sensor", nom "Alarme gaz" */

/* ---------- Paramètres de la tâche ---------- */
#define PERIODE_ALEXA_MS       5000     /* vérification des changements toutes les 5 s */
#define PERIODE_CAPTEUR_GAZ_MS 60000    /* température envoyée au plus 1 fois/min (limite SinricPro) */
#define ATTENTE_IP_LOG_MS      30000    /* message "toujours en attente" toutes les 30 s */
#define TACHE_ALEXA_PILE       4096     /* taille de pile (octets) */
#define TACHE_ALEXA_PRIORITE   1        /* même priorité que la boucle de détection */

/* ---------- Appareils SinricPro ---------- */
static sinricpro_device_handle_t s_mode_test = NULL;
static sinricpro_device_handle_t s_capteur_gaz = NULL;
static sinricpro_device_handle_t s_alarme_gaz = NULL;

/* Posé par l'événement SINRICPRO_EVENT_CONNECTED, effacé à la déconnexion */
static volatile bool s_connecte = false;
static volatile bool s_resynchroniser = false;  /* renvoyer l'état après une reconnexion */

/* -------------------------------------------------------------------------- */
/* Callback Alexa : "allume / éteins mode test"                                */
/* -------------------------------------------------------------------------- */
static bool alexa_mode_test(const char *device_id, bool *state, void *user_data)
{
    (void)device_id;
    (void)user_data;

    ESP_LOGI(TAG, "Alexa : mode test %s", *state ? "ACTIVÉ" : "DÉSACTIVÉ");
    aeyo_definir_mode_test(*state);  /* rapide : simple drapeau protégé par mutex */
    return true;                     /* true = commande acceptée, Alexa répond "OK" */
}

/* -------------------------------------------------------------------------- */
/* Événements de connexion au serveur SinricPro                                */
/* -------------------------------------------------------------------------- */
static void alexa_evenement(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;

    switch (id) {
    case SINRICPRO_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Connecté au serveur SinricPro : Alexa est opérationnelle");
        s_connecte = true;
        s_resynchroniser = true;
        break;
    case SINRICPRO_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Déconnecté de SinricPro (reconnexion automatique)");
        s_connecte = false;
        break;
    case SINRICPRO_EVENT_ERROR:
        ESP_LOGE(TAG, "Erreur SinricPro (vérifier APP_KEY / APP_SECRET)");
        break;
    default:
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* Attente de l'adresse IP (le Wi-Fi est démarré par wifi_mqtt.c)              */
/* -------------------------------------------------------------------------- */
/* Correction du crash "LoadProhibited" : l'ancienne version appelait
 * esp_netif_get_handle_from_ifkey() alors que la tâche "comm" n'avait pas
 * encore exécuté esp_netif_init() : la liste interne d'esp_netif n'existait
 * pas encore (pointeur NULL). On attend maintenant le bit "IP obtenue" de
 * l'event group de wifi_mqtt.c, posé par le gestionnaire IP_EVENT_STA_GOT_IP :
 * à ce moment-là, esp_netif, la boucle d'événements et le Wi-Fi sont prêts. */
static void attendre_ip(void)
{
    while (!wifi_mqtt_attendre_ip(ATTENTE_IP_LOG_MS)) {
        ESP_LOGI(TAG, "En attente du Wi-Fi...");
    }
}

/* -------------------------------------------------------------------------- */
/* Initialisation de SinricPro et des 3 appareils virtuels                     */
/* -------------------------------------------------------------------------- */
static bool alexa_init(void)
{
    sinricpro_config_t cfg = {
        .app_key = SINRIC_APP_KEY,
        .app_secret = SINRIC_APP_SECRET,
        .auto_reconnect = true,          /* reconnexion automatique après une coupure */
        .reconnect_interval_ms = 5000,
        .heartbeat_interval_ms = 0,      /* 0 = valeur par défaut du composant */
    };
    esp_err_t err = sinricpro_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sinricpro_init : %s", esp_err_to_name(err));
        return false;
    }

    /* Événements de connexion (boucle d'événements par défaut, créée par wifi_mqtt.c) */
    ESP_ERROR_CHECK(esp_event_handler_register(SINRICPRO_EVENT, ESP_EVENT_ANY_ID,
                                               &alexa_evenement, NULL));

    /* Appareil 1 : interrupteur "Mode test" */
    s_mode_test = sinricpro_switch_create(ID_MODE_TEST);
    /* Appareil 2 : capteur de température "Capteur gaz" (DHT11) */
    s_capteur_gaz = sinricpro_temperature_sensor_create(ID_CAPTEUR_GAZ);
    /* Appareil 3 : capteur de contact "Alarme gaz" (ouvert = ALARME) */
    s_alarme_gaz = sinricpro_contact_sensor_create(ID_ALARME_GAZ);

    if (s_mode_test == NULL || s_capteur_gaz == NULL || s_alarme_gaz == NULL) {
        ESP_LOGE(TAG, "Création des appareils impossible (Device Id invalide ?)");
        return false;
    }

    sinricpro_switch_on_power_state(s_mode_test, alexa_mode_test, NULL);

    /* Ouverture du WebSocket TLS (le composant gère ses propres tâches) */
    err = sinricpro_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sinricpro_start : %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* Tâche Alexa : connexion puis envoi des changements toutes les 5 s           */
/* -------------------------------------------------------------------------- */
static void tache_alexa(void *arg)
{
    (void)arg;

    /* Garde-fou : identifiants non remplis -> on n'essaie même pas */
    if (strncmp(SINRIC_APP_KEY, "TON_", 4) == 0 || strncmp(ID_MODE_TEST, "ID_", 3) == 0) {
        ESP_LOGW(TAG, "Identifiants SinricPro non renseignés dans alexa_service.c : Alexa désactivée");
        vTaskDelete(NULL);
    }

    attendre_ip();
    ESP_LOGI(TAG, "Wi-Fi prêt, connexion à SinricPro...");

    if (!alexa_init()) {
        ESP_LOGE(TAG, "Service Alexa arrêté (la détection de gaz continue normalement)");
        vTaskDelete(NULL);
    }

    bool contact_connu = false;       /* un état a-t-il déjà été accepté par le serveur ? */
    bool dernier_contact_alarme = false;
    int64_t dernier_envoi_gaz_us = 0; /* 0 = jamais envoyé */

    while (1) {
        aeyo_donnees_t d;
        if (s_connecte && aeyo_lire_donnees(&d)) {

            /* Après (re)connexion : l'interrupteur repart sur l'état réel et
             * tous les capteurs sont renvoyés */
            if (s_resynchroniser) {
                s_resynchroniser = false;
                sinricpro_switch_send_power_state_event(s_mode_test, aeyo_mode_test_actif(),
                                                        SINRICPRO_CAUSE_PHYSICAL_INTERACTION);
                contact_connu = false;
                dernier_envoi_gaz_us = 0;
            }

            /* --- Alarme gaz (contact) : envoyé à chaque changement d'état --- */
            if (!contact_connu || d.alarme != dernier_contact_alarme) {
                /* detected = true -> "fermé" (NORMAL) ; false -> "ouvert" (ALARME) */
                esp_err_t err = sinricpro_contact_sensor_send_contact_event(
                    s_alarme_gaz, !d.alarme, SINRICPRO_CAUSE_PHYSICAL_INTERACTION);
                if (err == ESP_OK) {
                    contact_connu = true;
                    dernier_contact_alarme = d.alarme;
                    ESP_LOGI(TAG, "Alarme gaz -> %s", d.alarme ? "OUVERT (ALARME)" : "FERMÉ (NORMAL)");

                    /* Notification sur le téléphone (application Sinric Pro) */
                    if (d.alarme) {
                        char msg[64];
                        snprintf(msg, sizeof(msg), "AEYO : fuite de gaz ! (%d mV)", d.tension_mv);
                        sinricpro_switch_send_notification(s_mode_test, msg);
                    }
                } else if (err != SINRICPRO_ERR_RATE_LIMITED) {
                    ESP_LOGW(TAG, "Envoi de l'alarme gaz échoué : %s", esp_err_to_name(err));
                }
                /* SINRICPRO_ERR_RATE_LIMITED : on réessaie au prochain passage */
            }

            /* --- Capteur gaz (température DHT11) : au plus 1 envoi par minute --- */
            int64_t maintenant = esp_timer_get_time();
            if (dernier_envoi_gaz_us == 0 ||
                maintenant - dernier_envoi_gaz_us >= (int64_t)PERIODE_CAPTEUR_GAZ_MS * 1000) {
                /* d.temp_c / d.hum_pct : dernière lecture valide du DHT11,
                 * ou 0.0 si aucune lecture n'a encore réussi */
                esp_err_t err = sinricpro_temperature_sensor_send_temperature_event(
                    s_capteur_gaz, d.temp_c, d.hum_pct, SINRICPRO_CAUSE_PERIODIC_POLL);
                if (err == ESP_OK) {
                    dernier_envoi_gaz_us = maintenant;
                    ESP_LOGI(TAG, "Capteur gaz -> %.1f °C, %.1f %%%s", (double)d.temp_c,
                             (double)d.hum_pct, d.dht_valide ? "" : " (DHT11 pas encore lu)");
                } else if (err != SINRICPRO_ERR_RATE_LIMITED) {
                    ESP_LOGW(TAG, "Envoi de la température échoué : %s", esp_err_to_name(err));
                }
            }
        }

        /* Attente bloquante : la tâche ne consomme rien entre deux passages
         * (compatible avec le Light Sleep automatique du mode ÉCO) */
        vTaskDelay(pdMS_TO_TICKS(PERIODE_ALEXA_MS));
    }
}

/* -------------------------------------------------------------------------- */
/* Fonction publique : lance la tâche Alexa                                    */
/* -------------------------------------------------------------------------- */
void alexa_service_demarrer(void)
{
    BaseType_t ok = xTaskCreate(tache_alexa, "alexa", TACHE_ALEXA_PILE,
                                NULL, TACHE_ALEXA_PRIORITE, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Création de la tâche Alexa impossible");
    }
}
