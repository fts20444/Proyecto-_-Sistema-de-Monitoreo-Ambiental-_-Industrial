# Sistema de Monitoreo Ambiental Industrial

## Proyecto
Sistema de monitoreo ambiental para instalaciones industriales del sector de calderas.

## Descripción
Este proyecto consiste en el desarrollo de un prototipo de monitoreo ambiental utilizando un ESP32, sensores y actuadores, con el objetivo de supervisar variables ambientales, visualizar información y generar alertas cuando se alcanzan determinados umbrales experimentales.

## Objetivo general
Desarrollar un sistema electrónico de monitoreo ambiental que permita adquirir, procesar y visualizar variables mediante sensores, e implementar una respuesta automática mediante actuadores.

## Componentes utilizados
- ESP32 DevKit
- Sensor MQ-135
- Sensor DHT11
- LCD 16x2 I2C
- Módulo de relé
- Ventilador de 5 V
- Buzzer
- Transistor 2N3904

## Variables monitoreadas
- CO₂ estimado (ppm)
- Temperatura (°C)
- Humedad relativa (%)
- Resistencia del MQ-135 (kΩ)

## Funcionamiento
El ESP32 recibe los datos de los sensores, realiza los cálculos correspondientes, visualiza las variables en el LCD y en el dashboard web, y activa el ventilador y la alarma sonora cuando se cumplen las condiciones programadas.

## Sistema de control
- Activación experimental: 1500 ppm
- Desactivación: 1200 ppm
- Control mediante histéresis

## Tecnologías
- Arduino IDE
- C/C++
- HTML
- Wi-Fi
- ESP32

## Limitaciones
El MQ-135 no es un sensor específico de CO₂. Las ppm presentadas son estimaciones experimentales y no corresponden a mediciones certificadas para seguridad industrial.

## Integrantes
- FREIMAN STEVEN TRILLERAS SANCHEZ
- ALEX VALENCIA GONGORA

## Institución
UNIVERSIDAD NACIONAL -SEDE MANIZALES

## Año
2026
