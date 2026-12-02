/*
 * ============================================================
 *  Inversor Trifasico — ESP8266 Access Point + Pagina Web
 * ============================================================
 *  O ESP8266 cria sua propria rede WiFi — sem roteador!
 *
 *  Rede criada:
 *    Nome (SSID) : Inversor_TCC
 *    Senha       : 12345678
 *    IP fixo     : 192.168.4.1
 *
 *  Como acessar:
 *    1. Conecte o celular na rede "Inversor_TCC"
 *    2. Abra o navegador e acesse: 192.168.4.1
 *
 *  LED onboard NodeMCU:
 *    Piscando lento (1s) = AP ativo, aguardando conexao
 *    Piscando rapido     = cliente conectado na pagina
 *
 *  Comunicacao UART com STM32:
 *    ESP8266 D7 (GPIO13) TX  ->  STM32 PD9 (USART3_RX)
 *    ESP8266 D8 (GPIO15) RX  ->  STM32 PD8 (USART3_TX)
 *    GND ESP8266             ->  GND STM32  (OBRIGATORIO)
 * ============================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <SoftwareSerial.h>

/* --- Configuracao do Access Point ------------------------- */
const char* AP_SSID     = "Inversor_TCC";
const char* AP_PASSWORD = "12345678";     /* Minimo 8 caracteres            */
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GATEWAY(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);

/* --- LED onboard NodeMCU ---------------------------------- */
/* LED onboard do NodeMCU V3 esta no GPIO2 (D4)              */
/* Logica invertida: LOW = aceso, HIGH = apagado             */
#define LED_PIN  2

/* --- Comunicacao serial com STM32 ------------------------- */
SoftwareSerial stm32Serial(15, 13);   /* RX=D8, TX=D7                       */

/* --- Servidor web na porta 80 ----------------------------- */
ESP8266WebServer server(80);

/* --- Estado do inversor ----------------------------------- */
bool pwm_running = false;
bool ipm_fault   = false;
String lastMessage = "Aguardando STM32...";

/* --- Temporizacao LED e status ---------------------------- */
unsigned long lastLedToggle     = 0;
unsigned long lastStatusRequest = 0;
const unsigned long STATUS_INTERVAL_MS = 1000;

/* ============================================================
 *  Pagina HTML
 * ============================================================ */
String buildPage()
{
    String color_status = pwm_running ? "#1D9E75" : "#888780";
    String text_status  = pwm_running ? "ATIVO"   : "PARADO";
    String color_fault  = ipm_fault   ? "#E24B4A" : "#1D9E75";
    String text_fault   = ipm_fault   ? "FALHA"   : "Normal";
    String btn_label    = pwm_running ? "Desligar PWM" : "Ligar PWM";
    String btn_color    = pwm_running ? "#993C1D" : "#0F6E56";
    String btn_disabled = (ipm_fault && !pwm_running) ? "disabled" : "";

    String html = "<!DOCTYPE html><html lang='pt-BR'>";
    html += "<head><meta charset='UTF-8'>";
    html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<title>Inversor TCC</title>";
    html += "<style>";
    html += "*{box-sizing:border-box;margin:0;padding:0}";
    html += "body{font-family:sans-serif;background:#1a1a1a;color:#e0e0e0;padding:20px}";
    html += "h1{font-size:20px;font-weight:500;margin-bottom:20px;color:#fff}";
    html += "h2{font-size:13px;font-weight:400;color:#666;margin-bottom:16px}";
    html += ".card{background:#2a2a2a;border-radius:12px;padding:16px 20px;margin-bottom:12px;border:0.5px solid #444}";
    html += ".label{font-size:12px;color:#888;margin-bottom:6px}";
    html += ".badge{display:inline-block;padding:4px 14px;border-radius:20px;font-size:13px;font-weight:500;color:#fff}";
    html += ".btn{display:block;width:100%;padding:14px;border-radius:10px;border:none;font-size:16px;font-weight:500;color:#fff;cursor:pointer;margin-top:8px}";
    html += ".btn:disabled{opacity:0.4;cursor:not-allowed}";
    html += ".grid{display:grid;grid-template-columns:1fr 1fr;gap:12px}";
    html += ".msg{font-size:11px;color:#555;margin-top:16px;text-align:center}";
    html += "</style>";
    html += "<meta http-equiv='refresh' content='2'>";
    html += "</head><body>";

    html += "<h1>Inversor Trifasico</h1>";
    html += "<h2>TCC — Feevale 2026</h2>";

    html += "<div class='grid'>";

    html += "<div class='card'>";
    html += "<div class='label'>Status PWM</div>";
    html += "<span class='badge' style='background:" + color_status + "'>" + text_status + "</span>";
    html += "</div>";

    html += "<div class='card'>";
    html += "<div class='label'>Protecao IPM</div>";
    html += "<span class='badge' style='background:" + color_fault + "'>" + text_fault + "</span>";
    html += "</div>";

    html += "</div>";

    html += "<div class='card'>";
    html += "<div class='label'>Ultima mensagem STM32</div>";
    html += "<div style='font-size:13px;margin-top:4px;color:#ccc'>" + lastMessage + "</div>";
    html += "</div>";

    html += "<form action='/toggle' method='POST'>";
    html += "<button class='btn' style='background:" + btn_color + "' " + btn_disabled + ">" + btn_label + "</button>";
    html += "</form>";

    if (ipm_fault)
    {
        html += "<form action='/resetfault' method='POST'>";
        html += "<button class='btn' style='background:#534AB7;margin-top:8px'>Resetar Falha IPM</button>";
        html += "</form>";
    }

    html += "<p class='msg'>Rede: Inversor_TCC &nbsp;|&nbsp; IP: 192.168.4.1 &nbsp;|&nbsp; Atualiza a cada 2s</p>";
    html += "</body></html>";

    return html;
}

/* ============================================================
 *  Handlers web
 * ============================================================ */
void handleRoot()
{
    server.send(200, "text/html", buildPage());
}

void handleToggle()
{
    if (ipm_fault && !pwm_running)
    {
        server.sendHeader("Location", "/");
        server.send(303);
        return;
    }

    if (pwm_running)
    {
        stm32Serial.println("CMD:STOP");
        lastMessage = "Enviado: STOP";
    }
    else
    {
        stm32Serial.println("CMD:START");
        lastMessage = "Enviado: START";
    }

    /* Aguarda resposta do STM32 por ate 500ms               */
    unsigned long t = millis();
    while (millis() - t < 500)
    {
        if (stm32Serial.available())
        {
            String resp = stm32Serial.readStringUntil('\n');
            resp.trim();
            lastMessage = resp;
            if (resp == "STATUS:1") pwm_running = true;
            if (resp == "STATUS:0") pwm_running = false;
            break;
        }
    }

    server.sendHeader("Location", "/");
    server.send(303);
}

void handleResetFault()
{
    ipm_fault = false;
    stm32Serial.println("CMD:RESETFAULT");
    lastMessage = "Falha resetada";
    server.sendHeader("Location", "/");
    server.send(303);
}

void handleNotFound()
{
    server.sendHeader("Location", "/");
    server.send(303);
}

/* ============================================================
 *  Leitura UART do STM32
 * ============================================================ */
void readSTM32()
{
    while (stm32Serial.available())
    {
        String msg = stm32Serial.readStringUntil('\n');
        msg.trim();
        if (msg.length() == 0) return;

        lastMessage = msg;
        if (msg == "STATUS:1") { pwm_running = true;  ipm_fault = false; }
        if (msg == "STATUS:0") { pwm_running = false; }
        if (msg == "FAULT:1")  { pwm_running = false; ipm_fault = true;  }
        if (msg == "FAULT:0")  { ipm_fault = false; }

        Serial.println("STM32: " + msg);
    }
}

/* ============================================================
 *  Requisicao periodica de status
 * ============================================================ */
void requestStatus()
{
    unsigned long now = millis();
    if (now - lastStatusRequest >= STATUS_INTERVAL_MS)
    {
        lastStatusRequest = now;
        stm32Serial.println("CMD:STATUS");
    }
}

/* ============================================================
 *  Piscada do LED onboard
 *  PWM parado  → pisca lento (1000ms)
 *  PWM rodando → pisca rapido (200ms)
 *  Fault IPM   → pisca muito rapido (100ms)
 * ============================================================ */
void updateLED()
{
    unsigned long interval;
    if      (ipm_fault)   interval = 100;
    else if (pwm_running) interval = 200;
    else                  interval = 1000;

    unsigned long now = millis();
    if (now - lastLedToggle >= interval)
    {
        lastLedToggle = now;
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
}

/* ============================================================
 *  Setup
 * ============================================================ */
void setup()
{
    Serial.begin(115200);
    Serial.println("\n\nInversor Trifasico — ESP8266 AP Mode");

    /* LED onboard                                            */
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);  /* Apagado no inicio       */

    /* Serial com STM32                                       */
    stm32Serial.begin(115200);

    /* Configura o Access Point                               */
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
    WiFi.softAP(AP_SSID, AP_PASSWORD);

    Serial.println("Access Point criado!");
    Serial.print("Rede WiFi : ");
    Serial.println(AP_SSID);
    Serial.print("Senha     : ");
    Serial.println(AP_PASSWORD);
    Serial.print("IP        : ");
    Serial.println(WiFi.softAPIP());
    Serial.println("Conecte o celular na rede acima e acesse o IP no navegador");

    /* Handlers do servidor                                   */
    server.on("/",           HTTP_GET,  handleRoot);
    server.on("/toggle",     HTTP_POST, handleToggle);
    server.on("/resetfault", HTTP_POST, handleResetFault);
    server.onNotFound(handleNotFound);

    server.begin();
    Serial.println("Servidor web iniciado!");
}

/* ============================================================
 *  Loop
 * ============================================================ */
void loop()
{
    server.handleClient();
    readSTM32();
    requestStatus();
    updateLED();
}
