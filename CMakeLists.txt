cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Numeracja wersji mostka. Schemat: MAJOR.MINOR.PATCH
#   MAJOR - zmiana architektury (partycje, protokol, API)
#   MINOR - nowa funkcja (nowy tryb, nowa ramka, nowy endpoint)
#   PATCH - poprawka bledu bez zmiany zachowania
# Wersja jest widoczna w UI (karta Firmware) i w logu startowym.
set(PROJECT_VER "2.8.0")

project(ioniq5_canfd_bridge)
