/*
 * AEYO - Service IA : détection d'objets YOLO11n (ESP-DL) à la demande
 *
 * Chaîne de traitement, pour chaque nom de fichier reçu dans la file :
 *   LittleFS (/littlefs/<nom>) -> tampon en PSRAM -> décodage JPEG (RGB888)
 *   -> YOLO11n 320x320 int8 (composant espressif/coco_detect)
 *   -> résultats (classe COCO, confiance, boîte) -> action selon la classe
 *
 * Remarque : YOLO11n est entraîné sur COCO (80 classes). Les classes
 * "hammer" (marteau) et "list" (liste) n'existent pas dans COCO ; on utilise
 * les classes COCO les plus proches, modifiables avec les #define ci-dessous :
 *   - acquittement : "stop sign" (11)
 *   - auto-test    : "scissors"  (76)  à la place de "hammer"
 *   - historique   : "book"      (73)  à la place de "list"
 *
 * APIs utilisées : esp_littlefs.h (joltwallet/littlefs), coco_detect.hpp,
 *                  dl_image_jpeg.hpp (ESP-DL), freertos/queue.h, esp_pm.h,
 *                  esp_heap_caps.h
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_pm.h"
#include "esp_littlefs.h"
#include "coco_detect.hpp"
#include "dl_image_jpeg.hpp"
#include "yolo_service.h"
#include "wifi_mqtt.h"   /* actions : acquittement, auto-test, historique, publication */

static const char *TAG = "AEYO_IA";

/* ---------- LittleFS ---------- */
#define LITTLEFS_POINT_MONTAGE  "/littlefs"            /* chemin de montage dans le VFS */
#define LITTLEFS_PARTITION      "littlefs"             /* nom dans partitions.csv */
#define YOLO_IMAGE_TAILLE_MAX   (512 * 1024)           /* refuse les JPEG > 512 Ko */

/* ---------- Classes COCO associées aux actions (modifiables) ---------- */
#define CLASSE_ACQUITTEMENT     11                     /* "stop sign" -> buzzer OFF */
#define CLASSE_AUTO_TEST        76                     /* "scissors"  -> clignotement LED */
#define CLASSE_HISTORIQUE       73                     /* "book"      -> 10 mesures sur MQTT */
#define SEUIL_CONFIANCE         0.70f                  /* confiance minimale : 70 % */
#define AUTO_TEST_CLIGNOTEMENTS 3                      /* nombre de clignotements */

/* ---------- File d'attente et tâche IA ---------- */
#define FILE_IA_LONGUEUR        4                      /* demandes en attente au maximum */
#define TACHE_IA_PILE           (20 * 1024)            /* pile en RAM interne (octets) */
#define TACHE_IA_PRIORITE       1                      /* même priorité que la boucle gaz */
#define TACHE_IA_COEUR          1                      /* cœur 1 : la boucle gaz est sur le cœur 0 */
#define TOPIC_RESULTAT          "aeyo/image/result"    /* résultat publié après chaque analyse */

/* Message transporté par la file d'attente */
typedef struct {
    char nom[YOLO_NOM_FICHIER_MAX];   /* nom du fichier, ex. "test.jpg" */
    char source[8];                   /* origine de la demande : "MQTT" ou "SERIE" */
} demande_ia_t;

static QueueHandle_t s_file_ia = NULL;
static bool s_littlefs_ok = false;
static COCODetect *s_detect = NULL;   /* modèle chargé une fois, gardé en PSRAM */

/* Noms des 80 classes COCO, dans l'ordre des index renvoyés par le modèle */
static const char *const COCO_CLASSES[80] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
};

/* Renvoie le nom d'une classe COCO (ou "inconnue" si l'index est hors plage) */
static const char *nom_classe(int index)
{
    return (index >= 0 && index < 80) ? COCO_CLASSES[index] : "inconnue";
}

/* -------------------------------------------------------------------------- */
/* Montage de la partition LittleFS                                            */
/* -------------------------------------------------------------------------- */
static bool littlefs_monter(void)
{
    esp_vfs_littlefs_conf_t conf = {};
    conf.base_path = LITTLEFS_POINT_MONTAGE;
    conf.partition_label = LITTLEFS_PARTITION;
    conf.format_if_mount_failed = false;   /* ne jamais effacer l'image flashée */
    conf.dont_mount = false;

    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Montage LittleFS impossible (%s) : partition \"%s\" absente ou vide ?",
                 esp_err_to_name(err), LITTLEFS_PARTITION);
        return false;
    }

    size_t total = 0, utilise = 0;
    if (esp_littlefs_info(LITTLEFS_PARTITION, &total, &utilise) == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS monté sur %s : %u / %u octets utilisés",
                 LITTLEFS_POINT_MONTAGE, (unsigned)utilise, (unsigned)total);
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* Vérifie qu'un nom de fichier est sûr : lettres, chiffres, '.', '_', '-'     */
/* (pas de '/' ni de "..", pour rester dans /littlefs)                         */
/* -------------------------------------------------------------------------- */
static bool nom_fichier_valide(const char *nom)
{
    size_t len = strlen(nom);
    if (len == 0 || len >= YOLO_NOM_FICHIER_MAX || strstr(nom, "..") != NULL) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        char c = nom[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!ok) {
            return false;
        }
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* Lecture d'un fichier complet dans un tampon alloué en PSRAM                 */
/* -------------------------------------------------------------------------- */
static uint8_t *fichier_lire(const char *chemin, size_t *taille_out)
{
    FILE *f = fopen(chemin, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Fichier introuvable : %s (tape \"ls\" pour voir les fichiers)", chemin);
        return NULL;
    }

    fseek(f, 0, SEEK_END);
    long taille = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (taille <= 0 || taille > YOLO_IMAGE_TAILLE_MAX) {
        ESP_LOGE(TAG, "Taille de fichier invalide : %ld octets", taille);
        fclose(f);
        return NULL;
    }

    /* L'image va en PSRAM : la RAM interne est réservée au Wi-Fi et aux piles */
    uint8_t *tampon = (uint8_t *)heap_caps_malloc(taille, MALLOC_CAP_SPIRAM);
    if (tampon == NULL) {
        ESP_LOGE(TAG, "Allocation PSRAM impossible (%ld octets) : PSRAM activée ?", taille);
        fclose(f);
        return NULL;
    }

    size_t lu = fread(tampon, 1, taille, f);
    fclose(f);
    if (lu != (size_t)taille) {
        ESP_LOGE(TAG, "Lecture incomplète : %u / %ld octets", (unsigned)lu, taille);
        heap_caps_free(tampon);
        return NULL;
    }

    *taille_out = (size_t)taille;
    return tampon;
}

/* -------------------------------------------------------------------------- */
/* Exécute l'action associée à une classe détectée                             */
/* Renvoie un texte court décrivant l'action (pour les logs et MQTT)           */
/* -------------------------------------------------------------------------- */
static const char *executer_action(int classe)
{
    switch (classe) {
    case CLASSE_ACQUITTEMENT:
        if (aeyo_acquitter_alarme()) {
            ESP_LOGW(TAG, "Action : alarme acquittée, buzzer coupé (LED rouge maintenue)");
            return "acquittement";
        }
        ESP_LOGI(TAG, "Action : aucune alarme en cours, rien à acquitter");
        return "acquittement_sans_alarme";

    case CLASSE_AUTO_TEST:
        ESP_LOGI(TAG, "Action : auto-test, %d clignotements des LED", AUTO_TEST_CLIGNOTEMENTS);
        aeyo_auto_test_leds(AUTO_TEST_CLIGNOTEMENTS);
        return "auto_test";

    case CLASSE_HISTORIQUE:
        if (wifi_mqtt_publier_historique()) {
            ESP_LOGI(TAG, "Action : historique publié sur aeyo/history");
            return "historique";
        }
        ESP_LOGW(TAG, "Action : historique non publié (MQTT non connecté)");
        return "historique_hors_ligne";

    default:
        return "aucune";
    }
}

/* -------------------------------------------------------------------------- */
/* Analyse d'une image : chargement, inférence, résultats, action              */
/* -------------------------------------------------------------------------- */
static void analyser_image(const demande_ia_t *demande)
{
    char chemin[sizeof(LITTLEFS_POINT_MONTAGE) + YOLO_NOM_FICHIER_MAX + 1];
    snprintf(chemin, sizeof(chemin), "%s/%s", LITTLEFS_POINT_MONTAGE, demande->nom);
    ESP_LOGI(TAG, "Demande %s : analyse de %s", demande->source, chemin);

    /* 1. Lecture du JPEG depuis LittleFS */
    size_t taille_jpeg = 0;
    uint8_t *jpeg = fichier_lire(chemin, &taille_jpeg);
    if (jpeg == NULL) {
        return;
    }

    /* 2. Décodage JPEG -> RGB888 (le tampon RGB est alloué par ESP-DL) */
    dl::image::jpeg_img_t jpeg_img = {.data = jpeg, .data_len = taille_jpeg};
    dl::image::img_t img = dl::image::sw_decode_jpeg(jpeg_img, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
    heap_caps_free(jpeg);
    if (img.data == NULL) {
        ESP_LOGE(TAG, "Décodage JPEG impossible (JPEG progressif ? utiliser un JPEG baseline)");
        return;
    }
    ESP_LOGI(TAG, "Image décodée : %u x %u pixels", img.width, img.height);

#if CONFIG_PM_ENABLE
    /* Pendant l'inférence : CPU à fréquence max (sinon esp_pm peut le laisser
     * à 40 MHz en mode ÉCO) */
    esp_pm_lock_handle_t verrou_cpu = NULL;
    ESP_ERROR_CHECK(esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "aeyo_ia", &verrou_cpu));
    ESP_ERROR_CHECK(esp_pm_lock_acquire(verrou_cpu));
#endif

    /* 3. Inférence (le modèle est chargé lors de la toute première analyse) */
    int64_t t0 = esp_timer_get_time();
    std::list<dl::detect::result_t> &resultats = s_detect->run(img);
    int64_t duree_ms = (esp_timer_get_time() - t0) / 1000;

#if CONFIG_PM_ENABLE
    ESP_ERROR_CHECK(esp_pm_lock_release(verrou_cpu));
    esp_pm_lock_delete(verrou_cpu);
#endif

    ESP_LOGI(TAG, "Inférence terminée en %lld ms, %u objet(s) détecté(s)",
             (long long)duree_ms, (unsigned)resultats.size());

    /* 4. Affichage de tous les résultats et choix de la classe "action" la
     *    plus sûre (parmi stop sign / scissors / book, au-dessus du seuil) */
    int classe_action = -1;
    float confiance_action = 0.0f;
    for (const auto &r : resultats) {
        ESP_LOGI(TAG, "  classe = %-14s (index %2d) | confiance = %5.1f %% | boîte = [%d, %d, %d, %d]",
                 nom_classe(r.category), r.category, r.score * 100.0f,
                 r.box[0], r.box[1], r.box[2], r.box[3]);

        bool classe_utile = (r.category == CLASSE_ACQUITTEMENT ||
                             r.category == CLASSE_AUTO_TEST ||
                             r.category == CLASSE_HISTORIQUE);
        if (classe_utile && r.score > SEUIL_CONFIANCE && r.score > confiance_action) {
            classe_action = r.category;
            confiance_action = r.score;
        }
    }

    /* L'image décodée n'est plus utile */
    heap_caps_free(img.data);

    /* 5. Action */
    const char *action = "aucune";
    if (classe_action >= 0) {
        ESP_LOGI(TAG, "Classe retenue : %s (%.1f %%)", nom_classe(classe_action),
                 confiance_action * 100.0f);
        action = executer_action(classe_action);
    } else {
        ESP_LOGI(TAG, "Aucune classe d'action au-dessus de %.0f %% : pas d'action",
                 SEUIL_CONFIANCE * 100.0f);
    }

    /* 6. Résultat publié sur MQTT (ignoré si MQTT n'est pas connecté) */
    char json[160];
    snprintf(json, sizeof(json),
             "{\"fichier\":\"%s\",\"classe\":\"%s\",\"confiance\":%.1f,\"action\":\"%s\",\"duree_ms\":%lld}",
             demande->nom, classe_action >= 0 ? nom_classe(classe_action) : "aucune",
             confiance_action * 100.0f, action, (long long)duree_ms);
    wifi_mqtt_publier(TOPIC_RESULTAT, json);
}

/* -------------------------------------------------------------------------- */
/* Tâche IA : attend les noms de fichiers dans la file et les analyse          */
/* -------------------------------------------------------------------------- */
static void tache_ia(void *arg)
{
    /* Modèle créé une seule fois et gardé en mémoire : les analyses suivantes
     * n'ont pas à le recharger. Le chargement réel a lieu au premier run(). */
    s_detect = new COCODetect();
    ESP_LOGI(TAG, "Tâche IA prête : envoie un nom de fichier (MQTT aeyo/image/run ou moniteur série)");

    demande_ia_t demande;
    while (1) {
        /* Attente bloquante : la tâche ne consomme rien tant qu'aucune demande
         * n'arrive (le Light Sleep reste possible) */
        if (xQueueReceive(s_file_ia, &demande, portMAX_DELAY) == pdTRUE) {
            analyser_image(&demande);
            ESP_LOGI(TAG, "PSRAM libre : %u octets",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Fonctions publiques                                                         */
/* -------------------------------------------------------------------------- */
extern "C" void yolo_service_demarrer(void)
{
    /* La file est créée avant tout : MQTT et la tâche série peuvent y écrire
     * dès qu'ils démarrent */
    s_file_ia = xQueueCreate(FILE_IA_LONGUEUR, sizeof(demande_ia_t));
    if (s_file_ia == NULL) {
        ESP_LOGE(TAG, "Création de la file IA impossible");
        return;
    }

    s_littlefs_ok = littlefs_monter();
    if (!s_littlefs_ok) {
        ESP_LOGE(TAG, "Service IA désactivé : LittleFS indisponible");
        return;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(tache_ia, "ia_yolo", TACHE_IA_PILE, NULL,
                                            TACHE_IA_PRIORITE, NULL, TACHE_IA_COEUR);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Création de la tâche IA impossible (RAM interne insuffisante ?)");
    }
}

extern "C" bool yolo_service_demander(const char *nom_fichier, const char *source)
{
    if (s_file_ia == NULL || !s_littlefs_ok) {
        ESP_LOGW(TAG, "Service IA indisponible : demande \"%s\" ignorée", nom_fichier);
        return false;
    }
    if (!nom_fichier_valide(nom_fichier)) {
        ESP_LOGW(TAG, "Nom de fichier refusé : \"%s\" (lettres, chiffres, . _ - ; %d caractères max)",
                 nom_fichier, YOLO_NOM_FICHIER_MAX - 1);
        return false;
    }

    demande_ia_t demande = {};
    strncpy(demande.nom, nom_fichier, sizeof(demande.nom) - 1);
    strncpy(demande.source, source, sizeof(demande.source) - 1);

    /* Pas d'attente : si la file est pleine, la demande est refusée */
    if (xQueueSend(s_file_ia, &demande, 0) != pdTRUE) {
        ESP_LOGW(TAG, "File IA pleine : demande \"%s\" ignorée", nom_fichier);
        return false;
    }
    ESP_LOGI(TAG, "Demande %s mise en file : %s", source, nom_fichier);
    return true;
}

extern "C" void yolo_service_lister_images(void)
{
    if (!s_littlefs_ok) {
        ESP_LOGW(TAG, "LittleFS non monté");
        return;
    }
    DIR *dir = opendir(LITTLEFS_POINT_MONTAGE);
    if (dir == NULL) {
        ESP_LOGE(TAG, "Impossible d'ouvrir %s", LITTLEFS_POINT_MONTAGE);
        return;
    }

    ESP_LOGI(TAG, "Fichiers dans %s :", LITTLEFS_POINT_MONTAGE);
    struct dirent *entree;
    while ((entree = readdir(dir)) != NULL) {
        char chemin[300];
        struct stat st;
        snprintf(chemin, sizeof(chemin), "%s/%s", LITTLEFS_POINT_MONTAGE, entree->d_name);
        long taille = (stat(chemin, &st) == 0) ? (long)st.st_size : -1;
        ESP_LOGI(TAG, "  %-31s %7ld octets", entree->d_name, taille);
    }
    closedir(dir);
}
