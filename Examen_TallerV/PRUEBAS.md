# Pruebas finales (etapas 1 a 4) — Examen Taller V (NUCLEO-F411RE)

Compilar con `APP=servo_adc` (valor por defecto), flashear, terminal a 115200 8N1.
Marcar cada casilla. Si algo falla, anotar lo que se ve y seguir con el resto.

## 0. Conexiones

| Módulo | Pin del módulo | Nucleo | Header Arduino |
|---|---|---|---|
| LCD (PCF8574, 0x21) | VCC / GND | 5V / GND | — |
| | SDA / SCL | PB9 / PB8 | D14 / D15 |
| RTC DS1307 (0x68) | VCC / GND | 5V / GND | — |
| | SDA / SCL | PB9 / PB8 (mismos que el LCD) | D14 / D15 |
| | SQ (onda cuadrada) | al osciloscopio, con pull-up de 10 kΩ a 3,3 V | — |
| | BAT | batería LIR2032 (2,0 a 3,5 V en BAT-GND) | — |
| Joystick | VCC / GND | 3V3 / GND | — |
| | VRx (eje Y del montaje) | PA4 | A2 (A0 dañado) |
| | VRy (eje X del montaje) | PA1 | A1 |
| | SW | PA10 | D2 |
| Servo SG90 | rojo / marrón | 5 V **externos** / GND (común con la Nucleo) | — |
| | naranja (señal) | PA6 | D12 |
| Generador de señales | señal / GND | PA4 o PA1 / GND | A2 o A1 |
| Osciloscopio MCO1 | — | PA8 | D7 |

Ojo: la señal del generador siempre entre 0 y 3,3 V (offset 1,65 V, amplitud ≤ 3 Vpp).

## 1. Prueba rápida de conexiones
- [ ] Mensaje de arranque: `SYSCLK: 100 MHz`, `LSE: OK`, `RTC DS1307: OK`, `LCD: 0x21`.
- [ ] `joy` cambia al mover el joystick; el botón cambia la vista del LCD.
- [ ] El LED de PH1 parpadea cada 250 ms.

## 2. Terminal e intérprete
- [ ] `help` lista los 14 comandos en columnas.
- [ ] `xyz` → `ERR: comando desconocido. Escriba help`.
- [ ] `joy 5` → `ERR: argumentos invalidos. Uso: joy`.
- [ ] Una línea de más de 64 caracteres → `ERR: linea demasiado larga`.
- [ ] `info` muestra SYSCLK, LSE, LED, ADC y tiempo encendido.

## 3. Joystick y LCD (vista joystick)
- [ ] En reposo: `Dir: CENTRO`, solo el `|` al centro.
- [ ] Derecha → barra X a la derecha y `DER`; arriba → barra Y y `ARRIBA`. (Si sale al revés: `JOY_INVERT_X/Y` en `joystick.c`.)
- [ ] La fila 1 muestra la frecuencia de muestreo (`1kHz` al arrancar).
- [ ] `joy` → `X: .... (.... mV) | Y: .... (.... mV)`.

## 4. Botón
- [ ] Cada pulsación cambia de vista una sola vez: joystick → reloj → servo → joystick.
- [ ] 10 pulsaciones rápidas = 10 cambios. Mantener presionado o soltar no cambia la vista.

## 5. RTC (vista reloj)
- [ ] `setdate 03 12 26` → `OK`; el LCD muestra `Jueves 03/12/2026`.
- [ ] `settime 18 45 00` → `OK`; **los segundos avanzan** en la vista del reloj.
- [ ] `hourfmt 12` → `06:45:xx PM`, `Formato:12h`. `hourfmt 24` → `18:45:xx`.
- [ ] `settime 00 00 00` en 12 h → `12:00:xx AM`.
- [ ] `sqw 1` → 1 Hz en el pin SQ (osciloscopio); `sqw 32k` → 32,768 kHz; `sqw off` → 0 V. El LCD muestra `SQW:...`.
- [ ] Errores: `settime 25 00 00`, `setdate 31 04 26`, `setdate 29 02 25` → `ERR`; `setdate 29 02 28` → `OK`.
- [ ] Desconectar el USB 1 minuto y reconectar: la hora siguió contando (prueba de la batería).

## 6. Servo (vista servo)
- [ ] `servo 0`, `servo 90`, `servo 180` → se mueve; la respuesta y el LCD dicen 500, 1500 y 2500 us.
- [ ] Osciloscopio en PA6: periodo de 20 ms (50 Hz) y pulso de 1,5 ms en 90°.
- [ ] `servomode joy` → sigue el eje X suavemente; el LCD dice `Modo: JOY`.
- [ ] `servomode manual` → vuelve al último ángulo de `servo`.
- [ ] Errores: `servo 200`, `servomode xx` → `ERR`.
- [ ] Si zumba o choca en los extremos: ajustar `SERVO_MIN_PULSE_US` / `SERVO_MAX_PULSE_US` en `servo.c`.

## 7. ADC con el generador (puntos 5b, 5c y 5d)
Generador: senoidal, offset 1,65 V, 1 Vpp, conectado a PA4 (A2).
- [ ] `rate 20000` → `OK: muestreo a 20000 Hz (TIM2: PSC = 99, ARR = 49)`; el LCD muestra `20kHz`; `info` dice `ADC: 20000 Hz`.
- [ ] `rate 30000` → informa la frecuencia real (30303 Hz, ARR = 32).
- [ ] `rate 50` y `rate 60000` → `ERR`.
- [ ] `capture` → `OK: capturando ...` y luego `OK: captura lista`.
- [ ] `adcdump` → encabezado con `dt` y 512 líneas `i,PA4,PA1`.
- [ ] Graficar (Excel o Python): a 20 kHz, una señal de 1 kHz se repite cada 20 muestras. Repetir con 800 Hz (25 muestras) y 3000 Hz (≈6,7 muestras).
- [ ] Frecuencia medida = frecuencia de muestreo / muestras por periodo.

## 8. MCO1 (puntos 2a, 2b y 3b)
- [ ] Al arrancar, osciloscopio en PA8: 20 MHz (PLL / 5). La vista del reloj muestra `MCO:PLL/5`.
- [ ] `mcosrc hsi` → 3,2 MHz (16 MHz / 5); `mcodiv 1` → 16 MHz.
- [ ] `mcosrc lse` → 32,768 kHz (con divisor 1). Si el LSE no arrancó → `ERR`.
- [ ] `mcosrc pll` + `mcodiv 4` → 25 MHz; `mcodiv 5` → 20 MHz. (`mcodiv 1` con PLL = 100 MHz: avisa que es muy alta.)
- [ ] `info` muestra `MCO1: PLL/5 = 20000000 Hz`.
- [ ] Errores: `mcosrc hse`, `mcodiv 6` → `ERR`.

## Notas del montaje
- El primer módulo RTC estaba dañado (respondía, pero su cristal no oscilaba). Con otro módulo funciona; el código no cambió.
- A0 (PA0) se dañó: el eje Y del joystick y el generador van ahora en A2 (PA4, ADC1_IN4).
