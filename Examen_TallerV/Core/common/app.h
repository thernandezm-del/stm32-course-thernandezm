/* Core/common/app.h
 * Autor: Tomas Hernandez Maya (thernandezm@unal.edu.co)
 * Interfaz entre main() y la aplicación que selecciona CMake.
 * Declara app_init() y app_loop() para que main() pueda llamarlas sin saber
 * cuál etapa se compiló: la variable APP de CMakeLists.txt decide cuál app.c
 * entra al build (una carpeta por etapa del examen; la etapa 1 es base), y
 * ese archivo es el que aporta las dos funciones.
 * En base, main() delega por esta interfaz el paso de bytes recibidos
 * por DMA a líneas de comandos y el envío de las respuestas por UART.
 * Ojo: como solo se compila un app.c a la vez, cada etapa puede definir sus
 * propios handlers y callbacks de la HAL (USART2_IRQHandler,
 * HAL_UART_RxCpltCallback, etc.) sin chocar con las demás etapas.
 */
#ifndef APP_H
#define APP_H

void app_init(void);   /* main() la llama una vez, después de HAL_Init(),
                        * de configurar el reloj y de arrancar el latido
                        * (heartbeat). Prepara la aplicación antes de entrar
                        * al bucle. */
void app_loop(void);   /* main() la llama en cada vuelta del bucle while(1).
                        * Procesa el trabajo pendiente fuera de la interrupción
                        * (como debe hacerse): los callbacks de la UART y del
                        * DMA solo dejan los datos y un aviso, y es aquí donde
                        * se procesan.
                        * Cada llamada debe regresar sin esperar nuevos datos,
                        * para que el bucle siga dando vueltas.
                        */

#endif
