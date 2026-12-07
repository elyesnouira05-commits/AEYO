# CMakeLists.txt du PROJET (racine), à ne pas confondre avec main/CMakeLists.txt
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Garde ici le nom de projet que tu avais déjà
project(aeyo)

# Crée l'image LittleFS à partir du dossier littlefs_image/ et la flashe dans
# la partition "littlefs" à chaque idf.py flash (fonction fournie par
# joltwallet/littlefs)
littlefs_create_partition_image(littlefs littlefs_image FLASH_IN_PROJECT)
