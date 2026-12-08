# ESP32S31_NT35510_Jet: Jet 3D 렌더러 데모
# ESP32-S31 + NT35510(800x480, 16비트 8080) + XPT2046 터치
# 원본: FNK0104S_Jet (ESP32-S3 + ST7796 SPI + FT6336 멀티터치)
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ESP32S31_NT35510_Jet)
