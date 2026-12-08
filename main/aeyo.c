/*
 * AEYO - Détecteur de gaz (ESP32-S3, ESP-IDF v6.1.1)
 *
 * Câblage :
 *   - MQ-5 (sortie analogique AO) -> GPIO1 (ADC1 canal 0)
 *   - LED verte                   -> GPIO5
 *   - LED rouge                   -> GPIO7
 *   - Buzzer (PWM LEDC)           -> GPIO10
 *   - DHT11 (température/humidité) -> GPIO4 (lu toutes les 5 s, tâche "dht")
 *
 * Règle métier (seuil stocké en NVS, 1200 mV par défaut) :
 *   - tension < seuil  : NORMAL (LED verte allumée, LED rouge éteinte, buzzer muet)
 *   - tension >= seuil : ALARME (LED rouge allumée, LED verte éteinte, buzzer actif)
 *
 * Mémoire non volatile (NVS) :
 *   - espace de noms "aeyo", clé "seuil_gaz_mv" (int32, en mV)
 *   - lue au démarrage, créée avec la valeur par défaut si elle n'existe pas
 *   - modifiable via sauvegarder_seuil() (écriture + commit + mise à jour en RAM)
 *
 * Communication distante (wifi_mqtt.c, tâche FreeRTOS séparée) :
 *   - télémétrie JSON sur "aeyo/telemetry" toutes les 5 s
 *   - nouveau seuil reçu sur "aeyo/config/set"
 *   - la mesure et le seuil sont partagés entre les tâches via un mutex
 *
 * Gestion d'énergie (esp_pm, Light Sleep automatique) :
 *   - mode ACTIF : alarme en cours ou alarme il y a moins de 30 s
 *       -> verrou ESP_PM_NO_LIGHT_SLEEP pris, mesure toutes les 500 ms
 *   - mode ÉCO   : aucune alarme depuis 30 s
 *       -> verrou relâché : l'ESP32-S3 passe en Light Sleep dès qu'aucune tâche
 *          ne travaille, et le timer de FreeRTOS (tickless idle) le réveille
 *          toutes les 2 s pour mesurer le gaz
 *       -> le Wi-Fi (modem-sleep) réveille aussi la puce à chaque beacon du
 *          point d'accès, ce qui permet de recevoir les messages MQTT
 *   - nécessite CONFIG_PM_ENABLE et CONFIG_FREERTOS_USE_TICKLESS_IDLE
 *     (voir sdkconfig.defaults)
 *
 * Intelligence artificielle (yolo_service.cpp, tâche FreeRTOS sur le cœur 1) :
 *   - YOLO11n (ESP-DL) sur une image de LittleFS choisie par l'utilisateur
 *   - le nom du fichier arrive par MQTT ("aeyo/image/run") ou par le moniteur
 *     série (tâche "serie" ci-dessous), puis passe par une file FreeRTOS
 *   - actions : "stop sign" -> acquittement (buzzer coupé),
 *               "scissors"  -> auto-test des LED,
 *               "book"      -> 10 dernières mesures publiées sur aeyo/history
 *
 * Historique : tableau circulaire des 10 dernières mesures (protégé par mutex)
 *
 * DHT11 (composant géré "esp-idf-lib/dht", tâche FreeRTOS "dht" sur le cœur 1) :
 *   - lecture toutes les 5 s ; une seconde tentative 2,5 s plus tard en cas d'échec
 *   - en cas d'échec : la dernière valeur valide est conservée (0.0 au départ)
 *   - température + humidité publiées dans "aeyo/telemetry" et envoyées à Alexa
 *
 * Moniteur série : taper un nom de fichier (ex. "test.jpg") puis Entrée, ou
 * "ls" pour lister les images. Fonctionne avec la console sur UART0 (puce
 * USB-UART CP210x/CH340) ou sur le port USB natif (USB Serial/JTAG).
 *
 * Amazon Alexa (alexa_service.c, tâche FreeRTOS séparée, service SinricPro) :
 *   - "Mode test"   : "Alexa, allume mode test" -> LED rouge allumée en continu
 *                     (la LED verte continue d'indiquer l'état réel du gaz)
 *   - "Capteur gaz" : vraie température (et humidité) du DHT11
 *   - "Alarme gaz"  : capteur de contact, ouvert = ALARME (routine Alexa)
 *
 * APIs utilisées : esp_adc/adc_oneshot.h + adc_cali (curve fitting), driver/gpio.h, driver/ledc.h,
 *                  nvs_flash.h + nvs.h, freertos/semphr.h, esp_pm.h, esp_timer.h,
 *                  driver/uart.h + uart_vfs.h + uart_wakeup.h ou
 *                  driver/usb_serial_jtag.h + usb_serial_jtag_vfs.h (selon la console)
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_pm.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#if CONFIG_ESP_CONSOLE_UART
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "driver/uart_wakeup.h"
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#endif
#include "wifi_mqtt.h"
#include "yolo_service.h"
#include "alexa_service.h"
#include "dht.h"

static const char *TAG = "AEYO";

/* ---------- Brochage ---------- */
#define PIN_LED_VERTE        GPIO_NUM_5
#define PIN_LED_ROUGE        GPIO_NUM_7
#define PIN_BUZZER           GPIO_NUM_10
#define PIN_DHT11            GPIO_NUM_4

/* ---------- ADC (MQ-5 sur GPIO1 = ADC1 canal 0) ---------- */
#define MQ5_ADC_UNIT         ADC_UNIT_1
#define MQ5_ADC_CANAL        ADC_CHANNEL_0
#define MQ5_ADC_ATTEN        ADC_ATTEN_DB_12      /* plage d'entrée ~0 à 3,1 V */
#define MQ5_ADC_BITWIDTH     ADC_BITWIDTH_DEFAULT /* 12 bits sur l'ESP32-S3 */

/* ---------- Règle métier ---------- */
#define SEUIL_GAZ_DEFAUT_MV  1200                 /* seuil d'alarme par défaut : 1,2 V */
#define SEUIL_GAZ_MIN_MV     100                  /* bornes acceptées pour un nouveau seuil */
#define SEUIL_GAZ_MAX_MV     3100                 /* (plage mesurable à 12 dB) */
#define PERIODE_MESURE_MS    500                  /* mode ACTIF : une mesure toutes les 500 ms */

/* ---------- NVS ---------- */
#define NVS_NAMESPACE        "aeyo"               /* espace de noms (15 caractères max) */
#define NVS_CLE_SEUIL        "seuil_gaz_mv"       /* clé du seuil (15 caractères max) */

/* ---------- Gestion d'énergie ---------- */
#define PERIODE_ECO_MS       2000                 /* mode ÉCO : réveil et mesure toutes les 2 s */
#define DELAI_AVANT_ECO_MS   30000                /* 30 s sans alarme avant le Light Sleep */
#define CPU_FREQ_MIN_MHZ     40                   /* fréquence mini (quartz 40 MHz) */
#define RAPPORT_PERIODE_MS   60000                /* rapport d'énergie toutes les 60 s */

/* ---------- Moniteur série ---------- */
#define SERIE_LIGNE_MAX      64                   /* longueur max d'une commande tapée */
#define SERIE_TACHE_PILE     4096                 /* pile de la tâche série (octets) */
#define SERIE_TACHE_PRIORITE 2                    /* réactive à la frappe, ne calcule rien */
#define SERIE_CONSOLE_ACTIVE_MS 60000             /* UART : Light Sleep bloqué 60 s après une frappe */

/* ---------- Auto-test des LED ---------- */
#define AUTO_TEST_DEMI_PERIODE_MS 300             /* 300 ms allumées, 300 ms éteintes */

/* ---------- Capteur DHT11 ---------- */
#define DHT_PERIODE_MS       5000                 /* une lecture toutes les 5 s */
#define DHT_DELAI_REESSAI_MS 2500                 /* 2e tentative après un échec (>= 1 s exigé par le DHT11) */
#define DHT_DELAI_DEMARRAGE_MS 2000               /* le DHT11 a besoin d'environ 1 s après la mise sous tension */
#define DHT_TACHE_PILE       3072                 /* pile de la tâche DHT (octets) */
#define DHT_TACHE_PRIORITE   3                    /* passe devant l'IA (lecture très courte) */
#define DHT_TACHE_COEUR      1                    /* cœur 1 : le Wi-Fi (cœur 0) n'est pas perturbé */
#define DHT_TEMP_MIN_C       -10.0f               /* bornes de plausibilité (DHT11 : 0..50 °C, */
#define DHT_TEMP_MAX_C       70.0f                /*  20..90 % HR) : au-delà, lecture rejetée  */
#define DHT_HUM_MIN_PCT      0.0f
#define DHT_HUM_MAX_PCT      100.0f

/* ---------- Buzzer (LEDC / PWM) ---------- */
#define BUZZER_LEDC_MODE     LEDC_LOW_SPEED_MODE  /* seul mode disponible sur l'S3 */
#define BUZZER_LEDC_TIMER    LEDC_TIMER_0
#define BUZZER_LEDC_CANAL    LEDC_CHANNEL_0
#define BUZZER_LEDC_RESOL    LEDC_TIMER_10_BIT    /* rapport cyclique de 0 à 1023 */
#define BUZZER_FREQ_HZ       2700                 /* fréquence typique d'un buzzer piézo */
#define BUZZER_DUTY_ACTIF    512                  /* 50 % : volume maximal pour un piézo */
#define BUZZER_DUTY_MUET     0

/* Valeurs approximatives utilisées si la calibration n'est pas disponible */
#define ADC_RAW_MAX          4095
#define ADC_PLAGE_APPROX_MV  3100

/* Handles globaux des pilotes */
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_cali_ok = false;

/* Seuil d'alarme courant en mV : chargé depuis la NVS au démarrage */
static int32_t s_seuil_gaz_mv = SEUIL_GAZ_DEFAUT_MV;

/* ---------- Données partagées entre tâches ---------- */
/* La boucle de détection écrit la mesure, la tâche réseau la lit, et la tâche
 * réseau peut modifier le seuil : tout accès passe par ce mutex. */
static SemaphoreHandle_t s_mutex_donnees = NULL;
static int  s_derniere_tension_mv = 0;
static bool s_derniere_alarme = false;
static bool s_mesure_valide = false;

/* Historique circulaire des dernières mesures (protégé par le même mutex) */
static aeyo_mesure_t s_historique[AEYO_HISTORIQUE_TAILLE];
static int s_hist_prochain = 0;                  /* case où écrire la prochaine mesure */
static int s_hist_nb = 0;                        /* nombre de cases remplies (max 10) */

/* Acquittement de l'alarme par l'IA : buzzer coupé jusqu'à la fin de l'alarme */
static bool s_alarme_acquittee = false;

/* Mode test demandé par Alexa : LED rouge forcée (protégé par le même mutex) */
static bool s_mode_test = false;

/* Dernières valeurs valides du DHT11 (protégées par le même mutex) */
static float s_temp_c = 0.0f;
static float s_hum_pct = 0.0f;
static bool  s_dht_valide = false;

/* ---------- État de la gestion d'énergie (utilisé par la boucle principale) ---------- */
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_verrou_actif = NULL; /* empêche le Light Sleep en mode ACTIF */
#endif
static bool    s_mode_eco = false;               /* false = ACTIF, true = ÉCO */
static int64_t s_debut_mode_us = 0;              /* instant du dernier changement de mode */
static int64_t s_cumul_actif_us = 0;             /* temps total passé en mode ACTIF */
static int64_t s_cumul_eco_us = 0;               /* temps total passé en mode ÉCO */
static uint32_t s_nb_passages_eco = 0;           /* nombre d'entrées en mode ÉCO */

/* -------------------------------------------------------------------------- */
/* Accès protégés aux données partagées                                        */
/* -------------------------------------------------------------------------- */
static int32_t seuil_lire(void)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    int32_t seuil = s_seuil_gaz_mv;
    xSemaphoreGive(s_mutex_donnees);
    return seuil;
}

static void mesure_publier(int tension_mv, bool alarme)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    s_derniere_tension_mv = tension_mv;
    s_derniere_alarme = alarme;
    s_mesure_valide = true;

    /* Ajout dans l'historique circulaire : la plus ancienne mesure est
     * écrasée quand les 10 cases sont pleines */
    s_historique[s_hist_prochain].horodatage_s = (uint32_t)(esp_timer_get_time() / 1000000);
    s_historique[s_hist_prochain].tension_mv = tension_mv;
    s_historique[s_hist_prochain].alarme = alarme;
    s_hist_prochain = (s_hist_prochain + 1) % AEYO_HISTORIQUE_TAILLE;
    if (s_hist_nb < AEYO_HISTORIQUE_TAILLE) {
        s_hist_nb++;
    }
    xSemaphoreGive(s_mutex_donnees);
}

/* Fonction publique (déclarée dans wifi_mqtt.h) : copie de l'historique,
 * de la plus ancienne à la plus récente mesure */
int aeyo_lire_historique(aeyo_mesure_t *out, int max)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    int nb = (s_hist_nb < max) ? s_hist_nb : max;
    /* Indice de la plus ancienne des "nb" mesures à copier */
    int debut = (s_hist_prochain - nb + AEYO_HISTORIQUE_TAILLE) % AEYO_HISTORIQUE_TAILLE;
    for (int i = 0; i < nb; i++) {
        out[i] = s_historique[(debut + i) % AEYO_HISTORIQUE_TAILLE];
    }
    xSemaphoreGive(s_mutex_donnees);
    return nb;
}

/* Fonction publique : acquittement demandé par l'IA ("stop sign") */
bool aeyo_acquitter_alarme(void)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    bool alarme_en_cours = s_mesure_valide && s_derniere_alarme;
    if (alarme_en_cours) {
        /* La boucle principale coupera le buzzer à sa prochaine mesure */
        s_alarme_acquittee = true;
    }
    xSemaphoreGive(s_mutex_donnees);
    return alarme_en_cours;
}

/* Lecture protégée de l'indicateur d'acquittement */
static bool alarme_acquittee_lire(void)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    bool acquittee = s_alarme_acquittee;
    xSemaphoreGive(s_mutex_donnees);
    return acquittee;
}

/* Remise à zéro de l'acquittement (nouvelle alarme ou retour à la normale) */
static void alarme_acquittee_effacer(void)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    s_alarme_acquittee = false;
    xSemaphoreGive(s_mutex_donnees);
}

/* Fonction publique (déclarée dans wifi_mqtt.h) : copie de la dernière mesure */
bool aeyo_lire_donnees(aeyo_donnees_t *out)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    bool valide = s_mesure_valide;
    out->tension_mv = s_derniere_tension_mv;
    out->alarme = s_derniere_alarme;
    out->seuil_mv = s_seuil_gaz_mv;
    out->temp_c = s_temp_c;
    out->hum_pct = s_hum_pct;
    out->dht_valide = s_dht_valide;
    xSemaphoreGive(s_mutex_donnees);
    return valide;
}

/* Enregistrement d'une lecture valide du DHT11 */
static void dht_publier(float temp_c, float hum_pct)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    s_temp_c = temp_c;
    s_hum_pct = hum_pct;
    s_dht_valide = true;
    xSemaphoreGive(s_mutex_donnees);
}

/* Fonction publique (déclarée dans wifi_mqtt.h) : appelée par Alexa.
 * La boucle principale applique le changement à sa prochaine mesure. */
void aeyo_definir_mode_test(bool actif)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    s_mode_test = actif;
    xSemaphoreGive(s_mutex_donnees);
}

/* Fonction publique (déclarée dans wifi_mqtt.h) : lecture du mode test */
bool aeyo_mode_test_actif(void)
{
    xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
    bool actif = s_mode_test;
    xSemaphoreGive(s_mutex_donnees);
    return actif;
}

/* -------------------------------------------------------------------------- */
/* Initialisation de la partition NVS                                          */
/* -------------------------------------------------------------------------- */
static void nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* Partition pleine ou d'un format plus récent : on l'efface puis on réessaie */
        ESP_LOGW(TAG, "Partition NVS invalide (%s), effacement...", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

/* -------------------------------------------------------------------------- */
/* Lecture du seuil depuis la NVS (création avec la valeur par défaut si absent) */
/* Appelée au démarrage, avant la tâche réseau : pas besoin du mutex ici       */
/* -------------------------------------------------------------------------- */
static void seuil_charger(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ouverture NVS impossible (%s), seuil par défaut : %d mV",
                 esp_err_to_name(err), SEUIL_GAZ_DEFAUT_MV);
        s_seuil_gaz_mv = SEUIL_GAZ_DEFAUT_MV;
        return;
    }

    int32_t valeur = 0;
    err = nvs_get_i32(handle, NVS_CLE_SEUIL, &valeur);
    if (err == ESP_OK) {
        /* Clé trouvée : on utilise la valeur enregistrée */
        s_seuil_gaz_mv = valeur;
        ESP_LOGI(TAG, "Seuil lu en NVS : %ld mV", (long)s_seuil_gaz_mv);
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* Premier démarrage : on crée la clé avec la valeur par défaut */
        s_seuil_gaz_mv = SEUIL_GAZ_DEFAUT_MV;
        err = nvs_set_i32(handle, NVS_CLE_SEUIL, s_seuil_gaz_mv);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Seuil absent en NVS, créé à %ld mV", (long)s_seuil_gaz_mv);
        } else {
            ESP_LOGE(TAG, "Création du seuil en NVS impossible (%s)", esp_err_to_name(err));
        }
    } else {
        /* Autre erreur de lecture : on garde la valeur par défaut */
        s_seuil_gaz_mv = SEUIL_GAZ_DEFAUT_MV;
        ESP_LOGE(TAG, "Lecture NVS impossible (%s), seuil par défaut : %d mV",
                 esp_err_to_name(err), SEUIL_GAZ_DEFAUT_MV);
    }

    nvs_close(handle);
}

/* -------------------------------------------------------------------------- */
/* Modifie le seuil : écriture en NVS + commit + mise à jour de la variable    */
/* (fonction publique déclarée dans wifi_mqtt.h, appelée depuis la tâche MQTT) */
/* -------------------------------------------------------------------------- */
void sauvegarder_seuil(int nouveau_seuil)
{
    /* Refuse les valeurs hors de la plage mesurable par l'ADC */
    if (nouveau_seuil < SEUIL_GAZ_MIN_MV || nouveau_seuil > SEUIL_GAZ_MAX_MV) {
        ESP_LOGE(TAG, "Seuil refusé : %d mV (plage autorisée %d à %d mV)",
                 nouveau_seuil, SEUIL_GAZ_MIN_MV, SEUIL_GAZ_MAX_MV);
        return;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ouverture NVS impossible (%s), seuil non sauvegardé",
                 esp_err_to_name(err));
        return;
    }

    err = nvs_set_i32(handle, NVS_CLE_SEUIL, (int32_t)nouveau_seuil);
    if (err == ESP_OK) {
        /* Le commit garantit l'écriture effective en flash */
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        /* Mise à jour protégée : la boucle de détection lit cette variable */
        xSemaphoreTake(s_mutex_donnees, portMAX_DELAY);
        s_seuil_gaz_mv = nouveau_seuil;
        xSemaphoreGive(s_mutex_donnees);
        ESP_LOGI(TAG, "Nouveau seuil sauvegardé : %d mV", nouveau_seuil);
    } else {
        ESP_LOGE(TAG, "Sauvegarde du seuil impossible (%s)", esp_err_to_name(err));
    }
}

/* -------------------------------------------------------------------------- */
/* Initialisation de l'ADC1 en mode oneshot + calibration                      */
/* -------------------------------------------------------------------------- */
static void adc_init(void)
{
    /* Création de l'unité ADC1 */
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = MQ5_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    /* Configuration du canal 0 (GPIO1) : atténuation 12 dB, résolution par défaut */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = MQ5_ADC_ATTEN,
        .bitwidth = MQ5_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, MQ5_ADC_CANAL, &chan_cfg));

    /* Calibration : l'ESP32-S3 utilise le schéma "curve fitting" (valeurs eFuse) */
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = MQ5_ADC_UNIT,
        .chan = MQ5_ADC_CANAL,
        .atten = MQ5_ADC_ATTEN,
        .bitwidth = MQ5_ADC_BITWIDTH,
    };
    esp_err_t err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
    if (err == ESP_OK) {
        s_cali_ok = true;
        ESP_LOGI(TAG, "Calibration ADC activée (curve fitting)");
    } else {
        ESP_LOGW(TAG, "Calibration ADC indisponible (%s), conversion approximative utilisée",
                 esp_err_to_name(err));
    }
#else
    ESP_LOGW(TAG, "Schéma de calibration non supporté, conversion approximative utilisée");
#endif
}

/* -------------------------------------------------------------------------- */
/* Initialisation des LED (GPIO5 et GPIO7 en sortie)                           */
/* -------------------------------------------------------------------------- */
static void leds_init(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << PIN_LED_VERTE) | (1ULL << PIN_LED_ROUGE),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_cfg));

    /* Les LED gardent leur état pendant le Light Sleep (pas de bascule
     * automatique vers la configuration "sommeil" des GPIO) */
    gpio_sleep_sel_dis(PIN_LED_VERTE);
    gpio_sleep_sel_dis(PIN_LED_ROUGE);

    /* LEDs éteintes au démarrage */
    gpio_set_level(PIN_LED_VERTE, 0);
    gpio_set_level(PIN_LED_ROUGE, 0);
}

/* -------------------------------------------------------------------------- */
/* Initialisation du LEDC (PWM) pour le buzzer sur GPIO10                      */
/* -------------------------------------------------------------------------- */
static void buzzer_init(void)
{
    /* Timer PWM : fixe la fréquence et la résolution */
    ledc_timer_config_t timer_cfg = {
        .speed_mode = BUZZER_LEDC_MODE,
        .timer_num = BUZZER_LEDC_TIMER,
        .duty_resolution = BUZZER_LEDC_RESOL,
        .freq_hz = BUZZER_FREQ_HZ,
        /* Horloge quartz (XTAL) : la fréquence du buzzer ne bouge pas quand
         * esp_pm abaisse la fréquence APB (DFS) */
        .clk_cfg = LEDC_USE_XTAL_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    /* Canal PWM relié au GPIO10, muet au démarrage */
    ledc_channel_config_t chan_cfg = {
        .gpio_num = PIN_BUZZER,
        .speed_mode = BUZZER_LEDC_MODE,
        .channel = BUZZER_LEDC_CANAL,
        .timer_sel = BUZZER_LEDC_TIMER,
        .duty = BUZZER_DUTY_MUET,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&chan_cfg));
}

/* Applique un rapport cyclique au buzzer (0 = muet) */
static void buzzer_set(uint32_t duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CANAL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CANAL));
}

/* -------------------------------------------------------------------------- */
/* Lecture du MQ-5 : renvoie la tension en mV, ou -1 en cas d'erreur           */
/* -------------------------------------------------------------------------- */
static int mq5_lire_mv(int *raw_out)
{
    int raw = 0;
    esp_err_t err = adc_oneshot_read(s_adc_handle, MQ5_ADC_CANAL, &raw);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Erreur de lecture ADC : %s", esp_err_to_name(err));
        return -1;
    }
    *raw_out = raw;

    int mv = 0;
    if (s_cali_ok) {
        /* Conversion précise brut -> mV grâce à la calibration */
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(s_cali_handle, raw, &mv));
    } else {
        /* Repli : conversion linéaire approximative */
        mv = raw * ADC_PLAGE_APPROX_MV / ADC_RAW_MAX;
    }
    return mv;
}

/* -------------------------------------------------------------------------- */
/* Gestion d'énergie : DFS + Light Sleep automatique (esp_pm)                  */
/* -------------------------------------------------------------------------- */
static void energie_init(void)
{
    s_debut_mode_us = esp_timer_get_time();

#if CONFIG_PM_ENABLE
    /* CPU entre 40 MHz et la fréquence par défaut, Light Sleep autorisé
     * quand aucun verrou n'est pris */
    esp_pm_config_t pm_cfg = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CPU_FREQ_MIN_MHZ,
        .light_sleep_enable = true,
    };
    ESP_ERROR_CHECK(esp_pm_configure(&pm_cfg));

    /* Verrou du mode ACTIF : pris au démarrage (chauffe du MQ-5, connexion
     * Wi-Fi), relâché après 30 s sans alarme */
    ESP_ERROR_CHECK(esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "aeyo_actif", &s_verrou_actif));
    ESP_ERROR_CHECK(esp_pm_lock_acquire(s_verrou_actif));

    ESP_LOGI(TAG, "Gestion d'énergie activée : %d-%d MHz, Light Sleep automatique",
             CPU_FREQ_MIN_MHZ, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
#else
    ESP_LOGW(TAG, "CONFIG_PM_ENABLE désactivé : pas de Light Sleep (voir sdkconfig.defaults)");
#endif
}

/* Change de mode (ACTIF <-> ÉCO) en prenant ou relâchant le verrou */
static void energie_changer_mode(bool eco)
{
    if (eco == s_mode_eco) {
        return;
    }

    /* Mise à jour des temps cumulés pour le rapport */
    int64_t maintenant = esp_timer_get_time();
    if (s_mode_eco) {
        s_cumul_eco_us += maintenant - s_debut_mode_us;
    } else {
        s_cumul_actif_us += maintenant - s_debut_mode_us;
    }
    s_debut_mode_us = maintenant;
    s_mode_eco = eco;

#if CONFIG_PM_ENABLE
    if (eco) {
        ESP_ERROR_CHECK(esp_pm_lock_release(s_verrou_actif));
    } else {
        ESP_ERROR_CHECK(esp_pm_lock_acquire(s_verrou_actif));
    }
#endif

    if (eco) {
        s_nb_passages_eco++;
        ESP_LOGI(TAG, "Mode ÉCO : Light Sleep autorisé, mesure toutes les %d ms", PERIODE_ECO_MS);
    } else {
        ESP_LOGI(TAG, "Mode ACTIF : Light Sleep bloqué, mesure toutes les %d ms", PERIODE_MESURE_MS);
    }
}

/* -------------------------------------------------------------------------- */
/* Rapport d'énergie (à recopier dans le rapport du projet)                    */
/* -------------------------------------------------------------------------- */
static void energie_rapport(void)
{
    /* Temps cumulés, en comptant la période en cours */
    int64_t maintenant = esp_timer_get_time();
    int64_t actif_us = s_cumul_actif_us + (s_mode_eco ? 0 : maintenant - s_debut_mode_us);
    int64_t eco_us = s_cumul_eco_us + (s_mode_eco ? maintenant - s_debut_mode_us : 0);
    int64_t total_us = actif_us + eco_us;
    int pct_eco = (total_us > 0) ? (int)((eco_us * 100) / total_us) : 0;

    /* Ligne au format CSV, facile à copier dans un tableur */
    ESP_LOGI(TAG, "RAPPORT;uptime_s=%lld;actif_s=%lld;eco_s=%lld;eco_pct=%d;passages_eco=%lu;mode=%s",
             (long long)(maintenant / 1000000), (long long)(actif_us / 1000000),
             (long long)(eco_us / 1000000), pct_eco, (unsigned long)s_nb_passages_eco,
             s_mode_eco ? "ECO" : "ACTIF");

#if CONFIG_PM_PROFILING
    /* Détail par verrou et temps passé dans chaque mode, dont le Light Sleep
     * (ligne "SLEEP" du tableau) */
    esp_pm_dump_locks(stdout);
#endif
}

/* -------------------------------------------------------------------------- */
/* Affiche l'état sur les LED (sans toucher au buzzer)                         */
/* -------------------------------------------------------------------------- */
static void leds_afficher(bool alarme)
{
    /* Mode test (Alexa) : LED rouge forcée. La LED verte indique toujours
     * l'état réel : rouge + verte allumées = mode test, gaz NORMAL. */
    bool rouge = alarme || aeyo_mode_test_actif();
    gpio_set_level(PIN_LED_ROUGE, rouge ? 1 : 0);
    gpio_set_level(PIN_LED_VERTE, alarme ? 0 : 1);
}

/* -------------------------------------------------------------------------- */
/* Applique l'état NORMAL ou ALARME aux sorties                                */
/* -------------------------------------------------------------------------- */
static void appliquer_etat(bool alarme)
{
    leds_afficher(alarme);
    buzzer_set(alarme ? BUZZER_DUTY_ACTIF : BUZZER_DUTY_MUET);
}

/* -------------------------------------------------------------------------- */
/* Auto-test des LED (action IA "scissors") : appelée depuis la tâche IA       */
/* -------------------------------------------------------------------------- */
void aeyo_auto_test_leds(int nb)
{
    for (int i = 0; i < nb; i++) {
        gpio_set_level(PIN_LED_ROUGE, 1);
        gpio_set_level(PIN_LED_VERTE, 1);
        vTaskDelay(pdMS_TO_TICKS(AUTO_TEST_DEMI_PERIODE_MS));
        gpio_set_level(PIN_LED_ROUGE, 0);
        gpio_set_level(PIN_LED_VERTE, 0);
        vTaskDelay(pdMS_TO_TICKS(AUTO_TEST_DEMI_PERIODE_MS));
    }

    /* Remise des LED dans l'état réel (une alarme a pu commencer pendant le
     * test ; le buzzer, lui, n'est jamais touché par l'auto-test) */
    aeyo_donnees_t d;
    bool alarme = aeyo_lire_donnees(&d) && d.alarme;
    leds_afficher(alarme);   /* tient aussi compte du mode test (Alexa) */
}

/* -------------------------------------------------------------------------- */
/* DHT11 : préparation de la broche GPIO4                                      */
/* -------------------------------------------------------------------------- */
static void dht_init(void)
{
    /* Ligne de données en drain ouvert (géré par la bibliothèque) : le
     * pull-up interne (~45 kΩ) sert de secours si le module n'a pas déjà sa
     * résistance de 10 kΩ (les modules sur petite carte l'ont en général). */
    gpio_reset_pin(PIN_DHT11);
    gpio_set_direction(PIN_DHT11, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(PIN_DHT11, GPIO_PULLUP_ONLY);
    gpio_set_level(PIN_DHT11, 1);   /* ligne au repos = niveau haut */
}

/* Une lecture complète, avec contrôle de plausibilité. Ne plante jamais :
 * toute erreur (timeout, checksum, valeur absurde) renvoie simplement false. */
static bool dht_lire(float *temp_c, float *hum_pct)
{
    float t = 0.0f;
    float h = 0.0f;
    esp_err_t err = dht_read_float_data(DHT_TYPE_DHT11, PIN_DHT11, &h, &t);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DHT11 : lecture échouée (%s)", esp_err_to_name(err));
        return false;
    }
    if (t < DHT_TEMP_MIN_C || t > DHT_TEMP_MAX_C || h < DHT_HUM_MIN_PCT || h > DHT_HUM_MAX_PCT) {
        ESP_LOGW(TAG, "DHT11 : valeurs rejetées (%.1f °C, %.1f %%)", (double)t, (double)h);
        return false;
    }
    *temp_c = t;
    *hum_pct = h;
    return true;
}

/* -------------------------------------------------------------------------- */
/* Tâche DHT11 : lecture toutes les 5 s, dernière valeur gardée si échec       */
/* -------------------------------------------------------------------------- */
static void tache_dht(void *arg)
{
    (void)arg;
    uint32_t echecs_consecutifs = 0;

    /* Laisser le capteur se stabiliser après la mise sous tension */
    vTaskDelay(pdMS_TO_TICKS(DHT_DELAI_DEMARRAGE_MS));

    while (1) {
        float t;
        float h;
        bool ok = dht_lire(&t, &h);

        /* Le DHT11 rate parfois une trame : une seconde tentative suffit
         * presque toujours (au moins 1 s entre deux lectures) */
        if (!ok) {
            vTaskDelay(pdMS_TO_TICKS(DHT_DELAI_REESSAI_MS));
            ok = dht_lire(&t, &h);
        }

        if (ok) {
            dht_publier(t, h);
            if (echecs_consecutifs > 0) {
                ESP_LOGI(TAG, "DHT11 : lecture rétablie après %lu échec(s)",
                         (unsigned long)echecs_consecutifs);
            }
            echecs_consecutifs = 0;
            ESP_LOGI(TAG, "DHT11 : température = %.1f °C | humidité = %.1f %%",
                     (double)t, (double)h);
        } else {
            echecs_consecutifs++;
            /* Rien n'est modifié : télémétrie et Alexa gardent la dernière
             * valeur valide (0.0 si aucune lecture n'a encore réussi) */
            ESP_LOGW(TAG, "DHT11 indisponible (%lu échec(s) de suite) : dernière valeur conservée",
                     (unsigned long)echecs_consecutifs);
        }

        /* Attente bloquante : compatible avec le Light Sleep du mode ÉCO */
        vTaskDelay(pdMS_TO_TICKS(DHT_PERIODE_MS));
    }
}

/* -------------------------------------------------------------------------- */
/* Moniteur série : initialisation de la lecture (UART0 ou USB Serial/JTAG)    */
/* -------------------------------------------------------------------------- */
#if CONFIG_ESP_CONSOLE_UART && CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_verrou_console = NULL; /* console UART "réveillée" */
static esp_timer_handle_t s_timer_console = NULL;    /* relâche le verrou après 60 s */
static bool s_console_active = false;

/* Fin de la fenêtre de saisie : le Light Sleep est de nouveau permis */
static void console_expiration(void *arg)
{
    if (s_console_active) {
        s_console_active = false;
        esp_pm_lock_release(s_verrou_console);
    }
}

/* Appelée à chaque caractère reçu : garde la puce éveillée pendant 60 s */
static void console_garder_eveillee(void)
{
    if (!s_console_active) {
        s_console_active = true;
        esp_pm_lock_acquire(s_verrou_console);
        ESP_LOGI(TAG, "Console série active pendant %d s", SERIE_CONSOLE_ACTIVE_MS / 1000);
    }
    esp_timer_stop(s_timer_console);
    esp_timer_start_once(s_timer_console, (uint64_t)SERIE_CONSOLE_ACTIVE_MS * 1000);
}
#endif

static bool serie_init(void)
{
#if CONFIG_ESP_CONSOLE_UART
    /* Console sur UART0 (port "UART"/"COM" de la carte, puce CP210x ou CH340) :
     * installation du pilote pour pouvoir lire les caractères reçus */
    ESP_ERROR_CHECK(uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0));
    uart_vfs_dev_use_driver(CONFIG_ESP_CONSOLE_UART_NUM);

#if CONFIG_PM_ENABLE
    /* En Light Sleep, l'UART ne reçoit rien : on autorise le réveil par
     * l'UART (quelques fronts sur RX), puis on garde la puce éveillée 60 s
     * pour que l'utilisateur puisse taper sa commande */
    uart_wakeup_cfg_t reveil = {};
    reveil.wakeup_mode = UART_WK_MODE_ACTIVE_THRESH;
    reveil.rx_edge_threshold = 3;
    ESP_ERROR_CHECK(uart_wakeup_setup(CONFIG_ESP_CONSOLE_UART_NUM, &reveil));
    ESP_ERROR_CHECK(esp_sleep_enable_uart_wakeup(CONFIG_ESP_CONSOLE_UART_NUM));

    ESP_ERROR_CHECK(esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "aeyo_console", &s_verrou_console));
    const esp_timer_create_args_t args = {
        .callback = console_expiration,
        .name = "console",
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_timer_console));
#endif
    ESP_LOGI(TAG, "Moniteur série : console sur UART%d", CONFIG_ESP_CONSOLE_UART_NUM);
    return true;

#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    /* Console sur le port USB natif (USB Serial/JTAG) : installation du pilote
     * et passage de la console dessus (sinon les logs peuvent se mélanger) */
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();
    ESP_LOGI(TAG, "Moniteur série : console sur USB Serial/JTAG");
    return true;

#else
    ESP_LOGW(TAG, "Moniteur série : console ni UART ni USB Serial/JTAG, saisie désactivée");
    return false;
#endif
}

/* Lit un caractère (bloquant). Renvoie false en cas d'erreur. */
static bool serie_lire_caractere(char *c)
{
#if CONFIG_ESP_CONSOLE_UART
    return uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, c, 1, portMAX_DELAY) == 1;
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    return usb_serial_jtag_read_bytes(c, 1, portMAX_DELAY) == 1;
#else
    (void)c;
    return false;
#endif
}

/* -------------------------------------------------------------------------- */
/* Tâche série : lit une ligne tapée dans le moniteur, puis l'exécute          */
/*   "ls"        -> liste des fichiers de /littlefs                            */
/*   "<fichier>" -> analyse IA de /littlefs/<fichier>                          */
/* -------------------------------------------------------------------------- */
static void tache_serie(void *arg)
{
    char ligne[SERIE_LIGNE_MAX];
    int len = 0;

    ESP_LOGI(TAG, "Moniteur série : tape un nom d'image (ex. test.jpg) puis Entrée, ou \"ls\"");

    while (1) {
        char c;
        if (!serie_lire_caractere(&c)) {
            continue;
        }

#if CONFIG_ESP_CONSOLE_UART && CONFIG_PM_ENABLE
        console_garder_eveillee();
#endif

        if (c == '\r' || c == '\n') {
            /* Fin de ligne : on ignore les lignes vides (et le '\n' qui suit '\r') */
            if (len == 0) {
                continue;
            }
            ligne[len] = '\0';
            len = 0;

            ESP_LOGI(TAG, "Commande série : %s", ligne);
            if (strcmp(ligne, "ls") == 0) {
                yolo_service_lister_images();
            } else {
                yolo_service_demander(ligne, "SERIE");
            }
        } else if (c == '\b' || c == 0x7f) {
            /* Retour arrière */
            if (len > 0) {
                len--;
            }
        } else if (c >= 0x20 && c < 0x7f && len < SERIE_LIGNE_MAX - 1) {
            /* Caractère imprimable ajouté à la ligne (les autres sont ignorés) */
            ligne[len++] = c;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Point d'entrée                                                              */
/* -------------------------------------------------------------------------- */
void app_main(void)
{
    ESP_LOGI(TAG, "Démarrage du détecteur de gaz AEYO");

    /* Mutex des données partagées : créé avant tout accès */
    s_mutex_donnees = xSemaphoreCreateMutex();
    configASSERT(s_mutex_donnees != NULL);

    /* La NVS doit être prête avant de lire le seuil (et avant le Wi-Fi) */
    nvs_init();
    seuil_charger();

    adc_init();
    leds_init();
    buzzer_init();
    dht_init();

    /* DFS + Light Sleep automatique (démarre en mode ACTIF) */
    energie_init();

    /* IA YOLO11n dans une tâche séparée, sur le cœur 1 : l'inférence (environ
     * 1 s) ne retarde jamais la détection de gaz, qui tourne sur le cœur 0.
     * Démarrée en premier pour que sa file d'attente existe avant que MQTT ou
     * le moniteur série ne lui envoient des noms de fichiers. */
    yolo_service_demarrer();

    /* Communication Wi-Fi + MQTT dans une tâche séparée : la boucle de
     * détection ci-dessous tourne même sans réseau */
    wifi_mqtt_demarrer();

    /* Alexa (SinricPro) dans sa propre tâche : elle attend que le Wi-Fi
     * ci-dessus ait une adresse IP, puis ouvre son WebSocket. Sans Internet,
     * elle attend sans rien bloquer. */
    alexa_service_demarrer();

    /* DHT11 dans sa propre tâche, sur le cœur 1 : la bibliothèque coupe les
     * interruptions de ce cœur pendant ~25 ms à chaque lecture (timing de la
     * trame), ce qui ne doit gêner ni le Wi-Fi ni la boucle de détection. */
    BaseType_t ok_dht = xTaskCreatePinnedToCore(tache_dht, "dht", DHT_TACHE_PILE, NULL,
                                                DHT_TACHE_PRIORITE, NULL, DHT_TACHE_COEUR);
    if (ok_dht != pdPASS) {
        ESP_LOGE(TAG, "Création de la tâche DHT11 impossible (la détection de gaz continue)");
    }

    /* Lecture du moniteur série dans sa propre tâche (bloquée en attente de
     * caractères : elle ne consomme rien quand personne ne tape) */
    if (serie_init()) {
        xTaskCreatePinnedToCore(tache_serie, "serie", SERIE_TACHE_PILE, NULL,
                                SERIE_TACHE_PRIORITE, NULL, 0);
    }

    /* Remarque : le MQ-5 a besoin d'un temps de chauffe (quelques minutes)
     * avant que ses mesures soient fiables. */

    bool alarme_precedente = false;
    bool premier_passage = true;
    bool buzzer_coupe = false;   /* true quand l'alarme en cours a été acquittée */
    bool mode_test_precedent = false;

    /* Le démarrage compte comme une "alarme" : 30 s en mode ACTIF au début */
    int64_t derniere_alarme_us = esp_timer_get_time();
    int64_t dernier_rapport_us = esp_timer_get_time();

    while (1) {
        int raw = 0;
        int mv = mq5_lire_mv(&raw);

        if (mv >= 0) {
            /* Comparaison avec le seuil courant (lu en NVS, modifiable par MQTT) */
            int32_t seuil = seuil_lire();
            bool alarme = (mv >= seuil);

            /* Mise à disposition de la mesure pour la télémétrie */
            mesure_publier(mv, alarme);

            ESP_LOGI(TAG, "MQ-5 : brut = %4d | tension = %4d mV | seuil = %ld mV | état = %s",
                     raw, mv, (long)seuil, alarme ? "ALARME" : "NORMAL");

            /* On ne met à jour les sorties que si l'état change. Chaque
             * changement d'état annule un éventuel acquittement précédent :
             * une nouvelle alarme fait de nouveau sonner le buzzer. */
            if (premier_passage || alarme != alarme_precedente) {
                alarme_acquittee_effacer();
                buzzer_coupe = false;
                appliquer_etat(alarme);
                if (alarme) {
                    ESP_LOGW(TAG, "FUITE DE GAZ DÉTECTÉE (%d mV >= %ld mV)", mv, (long)seuil);
                } else if (!premier_passage) {
                    ESP_LOGI(TAG, "Retour à la normale");
                }
                alarme_precedente = alarme;
                premier_passage = false;
            }

            /* Mode test activé ou désactivé par Alexa : mise à jour des LED */
            bool mode_test = aeyo_mode_test_actif();
            if (mode_test != mode_test_precedent) {
                leds_afficher(alarme);
                ESP_LOGW(TAG, "Mode test %s (commande Alexa)", mode_test ? "ACTIVÉ : LED rouge allumée" : "désactivé");
                mode_test_precedent = mode_test;
            }

            /* Acquittement demandé par l'IA : buzzer coupé, LED rouge maintenue */
            if (alarme && !buzzer_coupe && alarme_acquittee_lire()) {
                buzzer_set(BUZZER_DUTY_MUET);
                buzzer_coupe = true;
                ESP_LOGW(TAG, "Alarme acquittée : buzzer coupé (LED rouge maintenue)");
            }

            /* Choix du mode d'énergie : ACTIF pendant une alarme et 30 s après */
            int64_t maintenant = esp_timer_get_time();
            if (alarme) {
                derniere_alarme_us = maintenant;
                energie_changer_mode(false);
            } else if (maintenant - derniere_alarme_us >= (int64_t)DELAI_AVANT_ECO_MS * 1000) {
                energie_changer_mode(true);
            }
        }

        /* Rapport d'énergie périodique */
        if (esp_timer_get_time() - dernier_rapport_us >= (int64_t)RAPPORT_PERIODE_MS * 1000) {
            dernier_rapport_us = esp_timer_get_time();
            energie_rapport();
        }

        /* En mode ÉCO, cette attente de 2 s laisse la puce en Light Sleep :
         * c'est le timer de FreeRTOS (tickless idle) qui la réveille */
        vTaskDelay(pdMS_TO_TICKS(s_mode_eco ? PERIODE_ECO_MS : PERIODE_MESURE_MS));
    }
}
