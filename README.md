# TCC – Inversor Trifásico com STM32 e ESP8266

Firmware do Trabalho de Conclusão de Curso (Feevale, 2026).

![Bancada de testes](imagens/bancada.webp)

## Metodologia

- **Núcleo de controle:** STM32F767ZI Nucleo-144.
- **Fluxo do sistema:** ESP8266 (Wi‑Fi) → STM32 → IPM → motor.
- **Placa de potência customizada**, projetada em EAGLE.
- **Validação incremental:** testes em 24 VAC antes da tensão de rede.

![Diagrama de blocos do sistema](imagens/diagrama_blocos.png)

## Interface web

O ESP8266 cria a rede Wi‑Fi `Inversor_TCC`. Ao conectar e abrir `192.168.4.1` no navegador, aparece a tela de controle do inversor. Ela mostra o status, as correntes de fase U/V/W, os parâmetros (frequência, limite de sobrecorrente e rampas) e um terminal serial.

![Interface web servida pelo ESP8266](imagens/interface_web.png)

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `STM/inversor_1/Inversor_Trifasico/` | Projeto STM32CubeIDE (STM32F767ZI) – controle do inversor trifásico. Código principal em `Core/Src/main.c`; configuração dos periféricos em `Inversor_Trifasico.ioc`. |
| `arduino/esp_inversor_v9/` | Sketch do ESP8266 – interface web (access point Wi‑Fi) para comandar o inversor. O HTML da página está dentro do próprio `.ino`. |
| `arduino/esp_wifi_V1/` | Sketch do ESP8266 – primeira versão da comunicação Wi‑Fi. |
| `imagens/` | Fotos e diagramas usados neste README. |

## Como compilar

- **STM32:** abrir a pasta `Inversor_Trifasico` no STM32CubeIDE (File → Import → Existing Projects into Workspace) e compilar.
- **ESP8266:** abrir o `.ino` na Arduino IDE com o pacote de placas ESP8266 instalado.
