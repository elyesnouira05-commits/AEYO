# Composant principal du projet AEYO (détecteur de gaz)
# En ESP-IDF v6.x, les pilotes sont des composants séparés : il faut les déclarer.
# Les composants gérés (espressif/mqtt, espressif/coco_detect qui apporte ESP-DL,
# joltwallet/littlefs, sinricpro/esp-idf pour Alexa, esp-idf-lib/dht pour le
# DHT11) sont déclarés dans
# idf_component.yml : le Component Manager les ajoute automatiquement aux
# dépendances, il ne faut pas les écrire ici.
idf_component_register(
    SRCS "aeyo.c" "wifi_mqtt.c" "yolo_service.cpp" "alexa_service.c"   # le .cpp est compilé en C++
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_adc           # ADC oneshot + calibration
        esp_driver_gpio   # driver/gpio.h (LEDs, broche du DHT11)
        esp_driver_ledc   # driver/ledc.h (buzzer PWM)
        nvs_flash         # nvs_flash.h + nvs.h (seuil sauvegardé)
        esp_wifi          # esp_wifi.h (Wi-Fi station)
        esp_netif         # esp_netif.h (pile TCP/IP)
        esp_event         # esp_event.h (événements Wi-Fi / IP / MQTT / SinricPro)
        esp_pm            # esp_pm.h (DFS + Light Sleep automatique)
        esp_timer         # esp_timer.h (mode ÉCO, rapport, historique, console)
        esp_driver_uart   # driver/uart.h (lecture du moniteur série sur UART0)
        esp_driver_usb_serial_jtag  # driver/usb_serial_jtag.h (moniteur sur l'USB natif)
)
