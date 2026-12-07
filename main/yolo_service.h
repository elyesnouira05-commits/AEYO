/*
 * AEYO - Service IA : détection d'objets YOLO11n (ESP-DL) à la demande
 *
 * Rôle :
 *   - monter la partition LittleFS "littlefs" sur /littlefs
 *   - attendre des noms de fichiers dans une file d'attente FreeRTOS
 *     (remplie par MQTT "aeyo/image/run" ou par le moniteur série)
 *   - pour chaque nom : charger /littlefs/<nom>, décoder le JPEG, exécuter
 *     YOLO11n (modèle COCO, 80 classes), afficher les résultats
 *   - exécuter l'action associée à la classe détectée (> 70 % de confiance) :
 *       "stop sign" -> acquittement de l'alarme (buzzer coupé)
 *       "scissors"  -> auto-test des LED (3 clignotements)
 *       "book"      -> publication des 10 dernières mesures sur aeyo/history
 *
 * La tâche tourne sur le cœur 1 : la boucle de sécurité gaz (cœur 0) n'est
 * jamais bloquée pendant l'inférence.
 *
 * Fichier C++ (ESP-DL est une bibliothèque C++) : l'interface ci-dessous est
 * en C pour pouvoir être appelée depuis aeyo.c et wifi_mqtt.c.
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define YOLO_NOM_FICHIER_MAX  32   /* longueur max d'un nom de fichier, '\0' compris */

/* Crée la file d'attente et la tâche IA. À appeler AVANT wifi_mqtt_demarrer()
 * et la tâche série, pour que la file existe quand les messages arrivent. */
void yolo_service_demarrer(void);

/* Demande l'analyse d'une image de LittleFS (ex. "test.jpg").
 * "source" sert uniquement aux logs (ex. "MQTT", "SERIE").
 * Ne bloque pas : renvoie false si le nom est invalide ou si la file est pleine. */
bool yolo_service_demander(const char *nom_fichier, const char *source);

/* Affiche sur le moniteur la liste des fichiers présents dans /littlefs */
void yolo_service_lister_images(void);

#ifdef __cplusplus
}
#endif
