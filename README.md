# TCC – Inversor Trifásico com STM32 e ESP8266

Firmware do Trabalho de Conclusão de Curso (Feevale, 2026).

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `STM/inversor_1/Inversor_Trifasico/` | Projeto STM32CubeIDE (STM32F767ZI) – controle do inversor trifásico. Código principal em `Core/Src/main.c`; configuração dos periféricos em `Inversor_Trifasico.ioc`. |
| `arduino/esp_inversor_v9/` | Sketch do ESP8266 – interface web (access point Wi‑Fi) para comandar o inversor. |
| `arduino/esp_wifi_V1/` | Sketch do ESP8266 – primeira versão da comunicação Wi‑Fi. |

## Como compilar

- **STM32:** abrir a pasta `Inversor_Trifasico` no STM32CubeIDE (File → Import → Existing Projects into Workspace) e compilar.
- **ESP8266:** abrir o `.ino` na Arduino IDE com o pacote de placas ESP8266 instalado.
