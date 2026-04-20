# ESP32 - Control de Motor DC con puente H + PWM + Display 7 segmentos

proyecto en **ESP-IDF (ESP32)** para controlar **velocidad (0 - 100%)** y **sentido de giro** de un motor DC mediante un **puente H discreto**, usando;
-- Potenciometro (ADC) para ajustar el duty PWM.
-- Botones para cambiar dirección.
-- LEDs para indicar el sentido (verde = derechal, rojo = izquierda).
-- Display 7 segmentos (3 digitos) multiplexeado para mostrar 000 - 100.

---

## Funcionalidades
- PWM con **LEDC** (ESP_IDF): configuracion de timer/canal y actualización de duty con 'ledc_set_duty()' + 'ledc_update_duty()'.
- Lectura del potenciometro con **ADC oneshot** ('adc_oneshot_new_unit', 'adc_oneshot_onfig_channel', 'adc_oneshot_read').
- Multiplexeado del display con **GPTimer** ('gptimer_new_timer', callbacks, alarmas periodicas).
- Control de puente H por **diagonales** y protección anti-corto:
    - Nunca se enciende HS y LS del mismo lado simultaneamnte (evita *shoot-through*).
    - En cambio de direccin: rampa a 0 -> 'bridge_all_off()' -> espera -> nueva direccion.

---

## Hardware
- ESP32 (target: **esp32**)
- Motor DC de 12V
- Puente H discreto:
    - High-side (HS): MOSFET de canal P
    - Low-side (LS): MOSFET de canal N
    - Aislamiento con optoacopladores (4N25)
- Displays 7 segmentos (catodo común)
- 2 botones (derecha/izquierda)
- 2 LEDs (verde/rojo)
- Potenciometro (ADC1 / ADC_CHANNEL_6)

---

## Pinout

### Botones / LEDs
- BTN_DER: GPIO18
- BTN_IZQ: GPIO19
- LED_VERDE: GPIO4
- LED_ROJO: GPIO5

### Display 7 segmentos
- Segmentos A...G: {13, 12, 14, 27, 26, 25, 33}
- Digitos: DIG0 = GPIO22, DIG1 = GPIO23, DIS2 = GPIO32

### ADC
- Potenciometro: ADC_UNIT_1, ADC_CHANNEL_& (GPIO34)

### Puente H
- HS_L PWM: GPIO21 (LEDC ch0)
- HS_R PWM: GPIO17 (LEDC ch1)
- LS_L: GPIO16
- LS_R: GPIO15