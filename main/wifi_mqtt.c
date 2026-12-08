/*
 * AEYO - Communication distante (Wi-Fi + MQTT)
 *
 * Topics MQTT :
 *   - aeyo/telemetry  (publication, toutes les 5 s)
 *       {"tension_mv":873,"temp":24.5,"hum":55.0,"etat":"NORMAL","seuil_mv":1200}
 *       temp/hum : dernière lecture valide du DHT11 (0.0 tant qu'aucune n'a réussi)
 *   - aeyo/config/set (abonnement)
 *       message contenant un nombre, par ex. "1500" ou {"seuil_mv":1500}
 *       -> appel de sauvegarder_seuil(1500)
 *   - aeyo/image/run  (abonnement)
 *       nom d'un fichier image de LittleFS, par ex. "test.jpg"
 *       -> envoyé dans la file d'attente de la tâche YOLO
 *   - aeyo/history    (publication, à la demande de l'IA)
 *       {"nb":10,"mesures":[{"t_s":12,"tension_mv":845,"etat":"NORMAL"},...]}
 *   - aeyo/image/result (publication par yolo_service.cpp après chaque analyse)
 *
 * Énergie : le Wi-Fi est en modem-sleep (WIFI_PS_MIN_MODEM). La radio se coupe
 * entre deux beacons du point d'accès ; avec le Light Sleep automatique, la
 * puce dort entre ces beacons et se réveille pour recevoir les messages MQTT.
 *
 * APIs utilisées : esp_wifi.h, esp_netif.h, esp_event.h, mqtt_client.h
 * (en ESP-IDF v6.x, MQTT est le composant géré "espressif/mqtt",
 *  déclaré dans main/idf_component.yml)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "mqtt_client.h"
#include "wifi_mqtt.h"
#include "yolo_service.h"

static const char *TAG = "AEYO_NET";

/* ---------- Paramètres à adapter ---------- */
#define WIFI_SSID            "TUNISIETELECOM-2.4G-Ntt2"           /* nom du réseau (2,4 GHz uniquement) */
#define WIFI_MOT_DE_PASSE    "DqK8hAGk"   /* mot de passe du réseau */
#define MQTT_BROKER_IP       "192.168.100.8"       /* IP du PC qui fait tourner Mosquitto */
#define MQTT_BROKER_PORT     "1883"               /* port MQTT non chiffré */

/* ---------- Topics et cadence ---------- */
#define MQTT_BROKER_URI      "mqtt://" MQTT_BROKER_IP ":" MQTT_BROKER_PORT
#define TOPIC_TELEMETRIE     "aeyo/telemetry"
#define TOPIC_CONFIG_SET     "aeyo/config/set"
#define TOPIC_IMAGE_RUN      "aeyo/image/run"
#define TOPIC_HISTORIQUE     "aeyo/history"
#define PERIODE_TELEMETRIE_MS 5000                /* une publication toutes les 5 s */

/* ---------- Tâche de communication ---------- */
#define TACHE_COMM_PILE      4096                 /* taille de pile (octets) */
#define TACHE_COMM_PRIORITE  1                    /* même priorité que la boucle de détection */

/* Bit de l'event group : posé quand l'ESP32 a une adresse IP */
#define BIT_WIFI_CONNECTE    BIT0

static EventGroupHandle_t s_wifi_events = NULL;
static esp_mqtt_client_handle_t s_mqtt = NULL;
static volatile bool s_mqtt_connecte = false;

/* -------------------------------------------------------------------------- */
/* Gestionnaire des événements Wi-Fi et IP                                     */
/* -------------------------------------------------------------------------- */
static void wifi_evenement(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        /* Le pilote Wi-Fi est prêt : première tentative de connexion */
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* Connexion perdue (ou refusée) : on réessaie sans fin */
        wifi_event_sta_disconnected_t *info = (wifi_event_sta_disconnected_t *)data;
        xEventGroupClearBits(s_wifi_events, BIT_WIFI_CONNECTE);
        ESP_LOGW(TAG, "Wi-Fi déconnecté (raison %d), nouvelle tentative...", info->reason);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        /* Adresse IP obtenue : le réseau est utilisable */
        ip_event_got_ip_t *ip = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Wi-Fi connecté, IP = " IPSTR, IP2STR(&ip->ip_info.ip));
        xEventGroupSetBits(s_wifi_events, BIT_WIFI_CONNECTE);
    }
}

/* -------------------------------------------------------------------------- */
/* Initialisation du Wi-Fi en mode station                                     */
/* -------------------------------------------------------------------------- */
static void wifi_init_station(void)
{
    /* Remarque : l'event group s_wifi_events est créé dans wifi_mqtt_demarrer(),
     * AVANT le lancement des tâches, pour que la tâche Alexa puisse l'attendre
     * sans risque même si elle démarre avant celle-ci. */

    /* Pile TCP/IP + boucle d'événements par défaut + interface station */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    /* Pilote Wi-Fi avec la configuration par défaut */
    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    /* Abonnement aux événements utiles */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &wifi_evenement, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &wifi_evenement, NULL, NULL));

    /* Identifiants du réseau : on accepte au minimum le WPA2 */
    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_MOT_DE_PASSE,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Modem-sleep : la radio s'éteint entre les beacons (DTIM) du point
     * d'accès. Indispensable pour que le Light Sleep automatique fonctionne
     * avec le Wi-Fi connecté (WIFI_PS_NONE l'empêcherait). */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));

    ESP_LOGI(TAG, "Connexion au Wi-Fi \"%s\"...", WIFI_SSID);
}

/* -------------------------------------------------------------------------- */
/* Traitement d'un message reçu sur aeyo/config/set                            */
/* -------------------------------------------------------------------------- */
static void traiter_config(const char *data, int len)
{
    /* Copie dans un tampon terminé par '\0' (les données MQTT ne le sont pas) */
    char tampon[32];
    if (len <= 0 || len >= (int)sizeof(tampon)) {
        ESP_LOGW(TAG, "Message de configuration ignoré (taille %d)", len);
        return;
    }
    memcpy(tampon, data, len);
    tampon[len] = '\0';

    /* On cherche le premier nombre : accepte "1500" comme {"seuil_mv":1500} */
    const char *p = tampon;
    while (*p != '\0' && !isdigit((unsigned char)*p)) {
        p++;
    }
    if (*p == '\0') {
        ESP_LOGW(TAG, "Aucun nombre dans le message : \"%s\"", tampon);
        return;
    }

    long valeur = strtol(p, NULL, 10);
    ESP_LOGI(TAG, "Nouveau seuil reçu par MQTT : %ld mV", valeur);

    /* sauvegarder_seuil() vérifie la plage puis écrit en NVS */
    sauvegarder_seuil((int)valeur);
}

/* -------------------------------------------------------------------------- */
/* Traitement d'un message reçu sur aeyo/image/run                             */
/* -------------------------------------------------------------------------- */
static void traiter_image_run(const char *data, int len)
{
    /* Copie terminée par '\0', sans les espaces ni retours à la ligne
     * éventuels en début et en fin de message */
    char nom[YOLO_NOM_FICHIER_MAX];
    while (len > 0 && isspace((unsigned char)data[0])) {
        data++;
        len--;
    }
    while (len > 0 && isspace((unsigned char)data[len - 1])) {
        len--;
    }
    if (len <= 0 || len >= (int)sizeof(nom)) {
        ESP_LOGW(TAG, "Nom d'image ignoré (taille %d)", len);
        return;
    }
    memcpy(nom, data, len);
    nom[len] = '\0';

    ESP_LOGI(TAG, "Image demandée par MQTT : %s", nom);
    yolo_service_demander(nom, "MQTT");
}

/* Compare le topic d'un événement MQTT (non terminé par '\0') à un texte */
static bool topic_egal(esp_mqtt_event_handle_t evt, const char *topic)
{
    return evt->topic_len == (int)strlen(topic) &&
           strncmp(evt->topic, topic, evt->topic_len) == 0;
}

/* -------------------------------------------------------------------------- */
/* Gestionnaire des événements MQTT                                            */
/* -------------------------------------------------------------------------- */
static void mqtt_evenement(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t evt = (esp_mqtt_event_handle_t)data;

    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        /* Connecté au broker : (ré)abonnement aux topics de commande */
        s_mqtt_connecte = true;
        ESP_LOGI(TAG, "MQTT connecté à %s", MQTT_BROKER_URI);
        esp_mqtt_client_subscribe_single(s_mqtt, TOPIC_CONFIG_SET, 1);
        esp_mqtt_client_subscribe_single(s_mqtt, TOPIC_IMAGE_RUN, 1);
        break;

    case MQTT_EVENT_DISCONNECTED:
        /* Le client se reconnecte tout seul */
        s_mqtt_connecte = false;
        ESP_LOGW(TAG, "MQTT déconnecté, reconnexion automatique...");
        break;

    case MQTT_EVENT_DATA:
        /* On ne traite que les messages complets (pas découpés en morceaux) */
        if (evt->data_len != evt->total_data_len) {
            break;
        }
        if (topic_egal(evt, TOPIC_CONFIG_SET)) {
            traiter_config(evt->data, evt->data_len);
        } else if (topic_egal(evt, TOPIC_IMAGE_RUN)) {
            traiter_image_run(evt->data, evt->data_len);
        }
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGE(TAG, "Erreur MQTT (broker injoignable ?)");
        break;

    default:
        break;
    }
}

/* -------------------------------------------------------------------------- */
/* Démarrage du client MQTT                                                    */
/* -------------------------------------------------------------------------- */
static void mqtt_demarrer_client(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
    };
    s_mqtt = esp_mqtt_client_init(&mqtt_cfg);
    configASSERT(s_mqtt != NULL);

    ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_mqtt, MQTT_EVENT_ANY, mqtt_evenement, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt));
}

/* -------------------------------------------------------------------------- */
/* Publication de la télémétrie au format JSON                                 */
/* -------------------------------------------------------------------------- */
static void publier_telemetrie(void)
{
    aeyo_donnees_t d;
    if (!aeyo_lire_donnees(&d)) {
        return; /* aucune mesure encore disponible */
    }

    /* temp et hum : 1 décimale. En cas d'échec du DHT11, aeyo.c garde la
     * dernière valeur valide (ou 0.0 si aucune lecture n'a encore réussi). */
    char json[128];
    int len = snprintf(json, sizeof(json),
                       "{\"tension_mv\":%d,\"temp\":%.1f,\"hum\":%.1f,\"etat\":\"%s\",\"seuil_mv\":%ld}",
                       d.tension_mv, (double)d.temp_c, (double)d.hum_pct,
                       d.alarme ? "ALARME" : "NORMAL", (long)d.seuil_mv);
    if (len < 0 || len >= (int)sizeof(json)) {
        ESP_LOGW(TAG, "JSON de télémétrie tronqué");
        return;
    }

    int msg_id = esp_mqtt_client_publish(s_mqtt, TOPIC_TELEMETRIE, json, len, 0, 0);
    if (msg_id < 0) {
        ESP_LOGW(TAG, "Échec de publication de la télémétrie");
    } else {
        ESP_LOGI(TAG, "Télémétrie publiée : %s", json);
    }
}

/* -------------------------------------------------------------------------- */
/* Publication d'un message quelconque (utilisée aussi par yolo_service.cpp)   */
/* -------------------------------------------------------------------------- */
bool wifi_mqtt_publier(const char *topic, const char *message)
{
    if (s_mqtt == NULL || !s_mqtt_connecte) {
        return false;
    }
    /* esp_mqtt_client_publish est utilisable depuis n'importe quelle tâche */
    return esp_mqtt_client_publish(s_mqtt, topic, message, 0, 0, 0) >= 0;
}

/* -------------------------------------------------------------------------- */
/* Publication des 10 dernières mesures sur aeyo/history                       */
/* -------------------------------------------------------------------------- */
bool wifi_mqtt_publier_historique(void)
{
    aeyo_mesure_t hist[AEYO_HISTORIQUE_TAILLE];
    int nb = aeyo_lire_historique(hist, AEYO_HISTORIQUE_TAILLE);

    /* Construction du JSON, de la plus ancienne à la plus récente mesure */
    char json[768];
    int pos = snprintf(json, sizeof(json), "{\"nb\":%d,\"mesures\":[", nb);
    for (int i = 0; i < nb && pos < (int)sizeof(json); i++) {
        pos += snprintf(json + pos, sizeof(json) - pos,
                        "%s{\"t_s\":%lu,\"tension_mv\":%d,\"etat\":\"%s\"}",
                        (i > 0) ? "," : "", (unsigned long)hist[i].horodatage_s,
                        hist[i].tension_mv, hist[i].alarme ? "ALARME" : "NORMAL");
    }
    if (pos < (int)sizeof(json)) {
        snprintf(json + pos, sizeof(json) - pos, "]}");
    }

    ESP_LOGI(TAG, "Historique : %s", json);
    return wifi_mqtt_publier(TOPIC_HISTORIQUE, json);
}

/* -------------------------------------------------------------------------- */
/* Tâche de communication : Wi-Fi, MQTT puis publication périodique            */
/* -------------------------------------------------------------------------- */
static void tache_communication(void *arg)
{
    wifi_init_station();

    /* Attente de la première connexion Wi-Fi (la détection locale continue
     * pendant ce temps dans la boucle principale) */
    xEventGroupWaitBits(s_wifi_events, BIT_WIFI_CONNECTE, pdFALSE, pdTRUE, portMAX_DELAY);

    mqtt_demarrer_client();

    while (1) {
        if (s_mqtt_connecte) {
            publier_telemetrie();
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODE_TELEMETRIE_MS));
    }
}

/* -------------------------------------------------------------------------- */
/* Fonction publique : attente bloquante de l'adresse IP (Wi-Fi connecté)      */
/* -------------------------------------------------------------------------- */
bool wifi_mqtt_attendre_ip(uint32_t delai_ms)
{
    if (s_wifi_events == NULL) {
        /* wifi_mqtt_demarrer() n'a pas encore été appelée */
        return false;
    }
    TickType_t attente = (delai_ms == WIFI_ATTENTE_INFINIE) ? portMAX_DELAY
                                                            : pdMS_TO_TICKS(delai_ms);
    /* La tâche appelante est bloquée (0 % CPU) jusqu'à ce que le gestionnaire
     * IP_EVENT_STA_GOT_IP pose le bit. Le bit n'est pas effacé à la sortie
     * (pdFALSE) : plusieurs tâches peuvent attendre la même connexion. */
    EventBits_t bits = xEventGroupWaitBits(s_wifi_events, BIT_WIFI_CONNECTE,
                                           pdFALSE, pdTRUE, attente);
    return (bits & BIT_WIFI_CONNECTE) != 0;
}

/* -------------------------------------------------------------------------- */
/* Fonction publique : lance la tâche de communication                         */
/* -------------------------------------------------------------------------- */
void wifi_mqtt_demarrer(void)
{
    /* Event group créé ici, dans la tâche app_main, avant toute autre tâche
     * réseau : wifi_mqtt_attendre_ip() peut donc être appelée dès le retour
     * de cette fonction, quel que soit l'ordre d'exécution des tâches. */
    if (s_wifi_events == NULL) {
        s_wifi_events = xEventGroupCreate();
        configASSERT(s_wifi_events != NULL);
    }

    BaseType_t ok = xTaskCreate(tache_communication, "comm", TACHE_COMM_PILE,
                                NULL, TACHE_COMM_PRIORITE, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Création de la tâche de communication impossible");
    }
}
