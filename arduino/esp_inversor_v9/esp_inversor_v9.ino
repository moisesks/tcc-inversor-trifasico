/*
 * Inversor Trifasico — ESP8266 v7.0
 * Controle V/f estrito: frequência ajustável (10–60 Hz)
 * MI calculado automaticamente — slider de MOD removido da interface
 * Compatível com main.c v6.0
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

#define stm32   Serial
#define LED_PIN 16

const char*     AP_SSID     = "Inversor_TCC";
const char*     AP_PASSWORD = "12345678";
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GATEWAY(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);

ESP8266WebServer server(80);

bool   pwm_running = false;
bool   ipm_fault   = false;
float  mod_index   = 0.85f;
float  target_freq = 60.0f;   /* Hz — frequência de saída atual */
int    ramp_up_s   = 5;
int    ramp_down_s = 5;
float  oc_limit_a  = 1.50f;
String lastMsg     = "Aguardando STM32...";

float  current_u   = 0.0f;
float  current_v   = 0.0f;
float  current_w   = 0.0f;

#define LOG_SIZE 20
String  logBuf[LOG_SIZE];
uint8_t logHead  = 0;
uint8_t logCount = 0;

unsigned long lastLed     = 0;
unsigned long lastStatus  = 0;
unsigned long lastCurrent = 0;
const unsigned long STATUS_MS  = 2000;
const unsigned long CURRENT_MS = 600;

void addLog(const String& msg)
{
    logBuf[logHead] = msg;
    logHead = (logHead + 1) % LOG_SIZE;
    if (logCount < LOG_SIZE) logCount++;
}

void sendPage()
{
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, F("text/html"), "");

    server.sendContent(F(
        "<!DOCTYPE html><html lang='pt-BR'><head>"
        "<meta charset='UTF-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Inversor TCC</title>"
        "<link href='https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Barlow:wght@400;500;600&display=swap' rel='stylesheet'>"
        "<style>"
        "*{box-sizing:border-box;margin:0;padding:0}"
        ":root{--bg:#0d0f12;--sf:#151820;--bd:#252a38;--ac:#00e5ff;"
              "--gn:#00e676;--rd:#ff1744;--tx:#c8d0e0;--mt:#4a5468;"
              "--mn:'Share Tech Mono',monospace}"
        "body{font-family:'Barlow',sans-serif;background:var(--bg);color:var(--tx);"
             "padding:16px;max-width:540px;margin:0 auto}"
        ".hdr{display:flex;align-items:flex-end;justify-content:space-between;"
             "margin-bottom:20px;padding-bottom:12px;border-bottom:1px solid var(--bd)}"
        ".ht{font-size:15px;font-weight:600;color:#fff;letter-spacing:.04em}"
        ".hs{font-size:10px;color:var(--mt);font-family:var(--mn);margin-top:2px}"
        ".hi{font-family:var(--mn);font-size:10px;color:var(--ac);opacity:.7}"
        ".sec{font-size:10px;font-weight:600;color:var(--mt);text-transform:uppercase;"
             "letter-spacing:.12em;margin:20px 0 10px;display:flex;align-items:center;gap:8px}"
        ".sec::after{content:'';flex:1;height:1px;background:var(--bd)}"
        ".g2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}"
        ".g3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:8px}"
        ".card{background:var(--sf);border-radius:8px;padding:12px 14px;border:1px solid var(--bd)}"
        ".lb{font-size:10px;color:var(--mt);margin-bottom:5px;font-family:var(--mn)}"
        ".vl{font-size:16px;font-weight:600;color:#fff}"
        ".badge{display:inline-flex;align-items:center;gap:5px;padding:3px 10px;"
               "border-radius:4px;font-size:11px;font-weight:600;font-family:var(--mn)}"
        ".dot{width:6px;height:6px;border-radius:50%}"
        ".cg{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:4px}"
        ".pc{background:var(--sf);border:1px solid var(--bd);border-radius:10px;"
            "padding:14px 10px;text-align:center;position:relative;overflow:hidden;"
            "transition:border-color .3s}"
        ".pc.on{border-color:var(--pc,var(--ac))}"
        ".pc::before{content:'';position:absolute;top:0;left:0;right:0;height:2px;"
                    "background:var(--pc,var(--ac));opacity:.6}"
        ".pl{font-family:var(--mn);font-size:10px;color:var(--mt);margin-bottom:8px}"
        ".pv{font-family:var(--mn);font-size:22px;font-weight:700;"
            "color:var(--pc,var(--ac));line-height:1}"
        ".pu{font-size:10px;color:var(--mt);margin-top:3px;font-family:var(--mn)}"
        ".pbw{margin-top:10px;height:3px;background:var(--bd);border-radius:2px;overflow:hidden}"
        ".pb{height:100%;border-radius:2px;background:var(--pc,var(--ac));"
            "width:0%;transition:width .4s,background .3s}"
        ".u{--pc:#00e5ff}.v{--pc:#ff6b35}.w{--pc:#00e676}"
        ".wr{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:8px}"
        ".ww{background:var(--sf);border:1px solid var(--bd);border-radius:8px;padding:6px 8px}"
        ".wl{font-family:var(--mn);font-size:9px;color:var(--mt);margin-bottom:4px}"
        "canvas{width:100%;height:40px;display:block}"
        ".btn{display:block;width:100%;padding:12px;border-radius:8px;border:none;"
             "font-size:14px;font-weight:600;color:#fff;cursor:pointer;margin-top:8px;"
             "letter-spacing:.03em;font-family:'Barlow',sans-serif}"
        ".btn:disabled{opacity:.3;cursor:not-allowed}"
        ".bsm{display:inline-block;padding:5px 12px;font-size:11px;border-radius:6px;"
             "border:none;color:#fff;cursor:pointer;font-family:var(--mn)}"
        "input[type=range]{width:100%;accent-color:var(--ac);margin:6px 0;"
                          "touch-action:none}"
        "input[type=range]:disabled{accent-color:#4a5468;opacity:.4}"
        ".rp{display:flex;align-items:center;gap:10px;margin-bottom:12px}"
        ".rp label{font-size:11px;color:var(--mt);min-width:140px;font-family:var(--mn)}"
        ".rp span{font-size:12px;color:var(--tx);min-width:55px;text-align:right;"
                 "font-family:var(--mn)}"
        ".warn{background:#1a1000;border:1px solid #5a3010;border-radius:6px;"
              "padding:10px 14px;font-size:11px;color:#e08040;margin-top:8px;display:none}"
        ".fwarn{background:#0a1a2a;border:1px solid #1a4a6a;border-radius:6px;"
               "padding:8px 12px;font-size:10px;color:#5090b0;margin-bottom:10px;"
               "font-family:var(--mn)}"
        ".eb{font-family:var(--mn);font-size:10px;color:#ffd600;"
            "margin-top:6px;display:none;text-align:center;padding:4px;"
            "background:#1a1500;border-radius:4px}"
        "#term{background:#090b0e;border:1px solid var(--bd);border-radius:8px;"
              "padding:10px;height:160px;overflow-y:auto;font-family:var(--mn);"
              "font-size:10px;color:#4af;margin-top:6px;word-break:break-all}"
        "#term .e{color:#ff5555}#term .o{color:#50fa7b}#term .d{color:#ffb86c}"
        ".toast{position:fixed;bottom:24px;left:50%;transform:translateX(-50%);"
               "padding:9px 18px;border-radius:20px;font-size:12px;font-family:var(--mn);"
               "opacity:0;transition:opacity .3s;pointer-events:none;color:#fff}"
        ".ft{font-size:10px;color:var(--mt);text-align:center;margin-top:18px;"
            "font-family:var(--mn)}"
        "</style></head><body>"
    ));

    server.sendContent(F(
        "<div class='hdr'>"
          "<div><div class='ht'>INVERSOR TRIF&Aacute;SICO</div>"
          "<div class='hs'>TCC FEEVALE 2026 &mdash; STM32F767ZI + FSBB30CH60</div></div>"
          "<div class='hi'>192.168.4.1</div>"
        "</div>"

        "<div class='sec'>Status</div>"
        "<div class='g2'>"
          "<div class='card'><div class='lb'>INVERSOR</div>"
            "<span class='badge' id='br' style='background:#1c2030'>"
              "<span class='dot' id='dr' style='background:#4a5468'></span>"
              "<span id='tr'>PARADO</span></span></div>"
          "<div class='card'><div class='lb'>PROTE&Ccedil;&Atilde;O IPM</div>"
            "<span class='badge' id='bf' style='background:#1c2030'>"
              "<span class='dot' id='df' style='background:#00e676'></span>"
              "<span id='tf'>OK</span></span></div>"
        "</div>"
        "<button class='btn' id='bt' style='background:#0d3d2e'"
          " onclick='sendCmd(\"toggle\")'>LIGAR INVERSOR</button>"
        "<div class='warn' id='wf'>Fault ativo &mdash; verifique e clique RESETAR.</div>"
        "<button class='btn' id='brs' style='background:#2d1f6e;display:none'"
          " onclick='sendCmd(\"resetfault\")'>RESETAR FAULT</button>"

        "<div class='sec'>Corrente de Fase (RMS)</div>"
        "<div class='cg'>"
          "<div class='pc u' id='cu'><div class='pl'>FASE U</div>"
            "<div class='pv' id='vu'>---</div><div class='pu'>mA</div>"
            "<div class='pbw'><div class='pb' id='bu'></div></div></div>"
          "<div class='pc v' id='cv'><div class='pl'>FASE V</div>"
            "<div class='pv' id='vv'>---</div><div class='pu'>mA</div>"
            "<div class='pbw'><div class='pb' id='bv'></div></div></div>"
          "<div class='pc w' id='cw'><div class='pl'>FASE W</div>"
            "<div class='pv' id='vw'>---</div><div class='pu'>mA</div>"
            "<div class='pbw'><div class='pb' id='bw'></div></div></div>"
        "</div>"
        "<div class='wr'>"
          "<div class='ww'><div class='wl'>U</div><canvas id='wu'></canvas></div>"
          "<div class='ww'><div class='wl'>V</div><canvas id='wv'></canvas></div>"
          "<div class='ww'><div class='wl'>W</div><canvas id='ww2'></canvas></div>"
        "</div>"

        "<div class='sec'>Configura&ccedil;&atilde;o</div>"
        "<div class='g3'>"
          "<div class='card'><div class='lb'>MODULA&Ccedil;&Atilde;O</div>"
            "<div class='vl' id='cm'>--</div></div>"
          "<div class='card'><div class='lb'>FREQU&Ecirc;NCIA</div>"
            "<div class='vl' id='cfq'>-- Hz</div></div>"
          "<div class='card'><div class='lb'>LIMITE OC</div>"
            "<div class='vl' id='coc'>-- A</div></div>"
        "</div>"
        "<div class='g2'>"
          "<div class='card'><div class='lb'>RAMPA SUBIDA</div>"
            "<div class='vl' id='cru'>-- s</div></div>"
          "<div class='card'><div class='lb'>RAMPA DESCIDA</div>"
            "<div class='vl' id='crd'>-- s</div></div>"
        "</div>"

        "<div class='card' style='margin-top:8px'>"
          "<div class='fwarn' id='fwarn'>"
            "&#9432; Frequ&ecirc;ncia s&oacute; pode ser alterada com motor parado. "
            "O MI &eacute; ajustado automaticamente pela rela&ccedil;&atilde;o V/f."
          "</div>"
          "<div class='rp'>"
            "<label>Frequ&ecirc;ncia (10&ndash;60 Hz)</label>"
            "<input type='range' id='sfq' min='10' max='60' step='1' value='60' "
              "oninput=\"document.getElementById('lfq').innerText=this.value+' Hz';lockSliders()\">"
            "<span id='lfq'>60 Hz</span>"
          "</div>"

          "<div class='rp'><label>Limite OC (0.1&ndash;3.0 A)</label>"
            "<input type='range' id='soc' min='1' max='30' step='1' value='15'>"
            "<span id='loc'>1.5 A</span></div>"
          "<div class='rp'><label>Rampa Subida (1&ndash;30 s)</label>"
            "<input type='range' id='sru' min='1' max='30' step='1' value='5'>"
            "<span id='lru'>5 s</span></div>"
          "<div class='rp'><label>Rampa Descida (1&ndash;30 s)</label>"
            "<input type='range' id='srd' min='1' max='30' step='1' value='5'>"
            "<span id='lrd'>5 s</span></div>"
          "<div class='eb' id='eb'>&#9679; par&acirc;metros alterados &mdash; clique Aplicar</div>"
          "<button class='btn' style='background:#0d2a4a' onclick='apply()'>APLICAR PAR&Acirc;METROS</button>"
        "</div>"

        "<div class='sec'>Terminal Serial</div>"
        "<div id='term'><span style='color:#4a5468'>Aguardando STM32...</span></div>"
        "<button class='bsm' style='background:#1c2030;margin-top:6px'"
          " onclick='clr()'>limpar</button>"
        "<div class='toast' id='toast'></div>"
        "<div class='ft'>Inversor_TCC &nbsp;&middot;&nbsp; 192.168.4.1 &nbsp;&middot;&nbsp; 115200 baud &nbsp;&middot;&nbsp; V/f v7.0</div>"
    ));

    server.sendContent(F(
        "<script>"
        "var H={u:[],v:[],w:[]},MH=40,IM=2000;"
        "var dirty=false;"

        "function lockSliders(){"
          "dirty=true;"
          "document.getElementById('eb').style.display='block';"
        "}"

        "window.onload=function(){"
          "var sliders=[{id:'soc',lbl:'loc',fmt:function(v){return (v/10).toFixed(1)+' A';}}"
                      ",{id:'sru',lbl:'lru',fmt:function(v){return v+' s';}}"
                      ",{id:'srd',lbl:'lrd',fmt:function(v){return v+' s';}}];"
          "sliders.forEach(function(s){"
            "var el=document.getElementById(s.id);"
            "el.addEventListener('input',function(){"
              "document.getElementById(s.lbl).innerText=s.fmt(this.value);"
              "lockSliders();"
            "});"
            "el.addEventListener('touchstart',function(){lockSliders();},{passive:true});"
            "el.addEventListener('mousedown',function(){lockSliders();});"
          "});"
          "/* freq slider já tem oninput inline */"
          "var fq=document.getElementById('sfq');"
          "fq.addEventListener('touchstart',function(){lockSliders();},{passive:true});"
          "fq.addEventListener('mousedown',function(){lockSliders();});"
        "};"

        "function ph(k,v){H[k].push(v);if(H[k].length>MH)H[k].shift();}"

        "function dw(id,d,c){"
          "var cv=document.getElementById(id);if(!cv)return;"
          "var W=cv.offsetWidth||100,Hh=40;"
          "cv.width=W;cv.height=Hh;"
          "var x=cv.getContext('2d');"
          "x.clearRect(0,0,W,Hh);"
          "x.strokeStyle='#252a38';x.lineWidth=1;"
          "x.beginPath();x.moveTo(0,Hh-1);x.lineTo(W,Hh-1);x.stroke();"
          "if(d.length<2)return;"
          "x.strokeStyle=c;x.lineWidth=1.5;x.beginPath();"
          "for(var i=0;i<d.length;i++){"
            "var px=i*(W/(MH-1));"
            "var py=Hh-1-(Math.abs(d[i])/IM)*(Hh-2);"
            "if(py<1)py=1;"
            "i?x.lineTo(px,py):x.moveTo(px,py);}"
          "x.stroke();}"

        "function updI(u,v,w){"
          "var ps=[{i:'u',v:u,c:'#00e5ff'},{i:'v',v:v,c:'#ff6b35'},{i:'w',v:w,c:'#00e676'}];"
          "ps.forEach(function(p){"
            "var el=document.getElementById('v'+p.i);"
            "var b=document.getElementById('b'+p.i);"
            "var cd=document.getElementById('c'+p.i);"
            "if(el)el.innerText=Math.round(Math.abs(p.v));"
            "var pct=Math.min(100,Math.abs(p.v)/IM*100);"
            "if(b){b.style.width=pct+'%';b.style.background=pct>80?'#ff1744':p.c;}"
            "if(cd)cd.classList.toggle('on',Math.abs(p.v)>5);"
            "ph(p.i,p.v);});"
          "dw('wu',H.u,'#00e5ff');dw('wv',H.v,'#ff6b35');dw('ww2',H.w,'#00e676');}"

        "function toast(m,ok){"
          "var t=document.getElementById('toast');"
          "t.innerText=m;t.style.background=ok?'#00695c':'#b71c1c';"
          "t.style.opacity='1';setTimeout(function(){t.style.opacity='0';},2000);}"

        "function sendCmd(c){"
          "fetch('/cmd?v='+c,{method:'POST'})"
          ".then(r=>r.text()).then(function(t){toast(t,true);updSt();})"
          ".catch(function(){toast('Erro',false);});}"

        "function apply(){"
          "var fq = document.getElementById('sfq').value;"
          "var oc =(document.getElementById('soc').value/10).toFixed(2);"
          "var ru = document.getElementById('sru').value;"
          "var rd = document.getElementById('srd').value;"
          "fetch('/setparams?freq='+fq+'&oc='+oc+'&rampup='+ru+'&rampdown='+rd,"
                "{method:'POST'})"
          ".then(r=>r.text()).then(function(){"
            "dirty=false;"
            "document.getElementById('eb').style.display='none';"
            "toast('Par\u00e2metros aplicados',true);"
            "updSt();})"
          ".catch(function(){toast('Erro',false);});}"

        "function clr(){"
          "fetch('/clearlog',{method:'POST'});"
          "document.getElementById('term').innerHTML='';}"

        "function addLog(m){"
          "var d=document.getElementById('term');"
          "var s=document.createElement('div');"
          "var t=new Date().toLocaleTimeString('pt-BR',{hour12:false});"
          "var c='';"
          "if(m.indexOf('FAULT')>=0)c='e';"
          "else if(m.indexOf('STATUS:1')>=0||m.indexOf('CAL:OK')>=0)c='o';"
          "else if(m.indexOf('IU:')>=0||m.indexOf('FREQ:')>=0)c='d';"
          "s.className=c;s.innerText='['+t+'] '+m;"
          "d.appendChild(s);"
          "while(d.children.length>60)d.removeChild(d.firstChild);"
          "d.scrollTop=d.scrollHeight;}"

        "function updSt(){"
          "fetch('/api/status').then(r=>r.json()).then(function(d){"
            "document.getElementById('dr').style.background=d.run?'#00e676':'#4a5468';"
            "document.getElementById('tr').innerText=d.run?'RODANDO':'PARADO';"
            "document.getElementById('br').style.background=d.run?'#0a2a1a':'#1c2030';"
            "document.getElementById('df').style.background=d.flt?'#ff1744':'#00e676';"
            "document.getElementById('tf').innerText=d.flt?'FALHA':'OK';"
            "var b=document.getElementById('bt');"
            "b.innerText=d.run?'PARAR INVERSOR':'LIGAR INVERSOR';"
            "b.style.background=d.run?'#3d0d0d':'#0d3d2e';"
            "b.disabled=d.flt&&!d.run;"
            "document.getElementById('wf').style.display=d.flt?'block':'none';"
            "document.getElementById('brs').style.display=d.flt?'block':'none';"
            "document.getElementById('cm').innerText=d.mod.toFixed(2);"
            "document.getElementById('cfq').innerText=d.freq.toFixed(1)+' Hz';"
            "document.getElementById('coc').innerText=d.oc.toFixed(2)+' A';"
            "document.getElementById('cru').innerText=d.rampup+' s';"
            "document.getElementById('crd').innerText=d.rampdown+' s';"
            "/* Desabilita slider de frequência com motor ligado */"
            "var sfq=document.getElementById('sfq');"
            "sfq.disabled=d.run;"
            "if(!dirty){"
              "document.getElementById('sfq').value=Math.round(d.freq);"
              "document.getElementById('lfq').innerText=Math.round(d.freq)+' Hz';"
              "document.getElementById('soc').value=Math.round(d.oc*10);"
              "document.getElementById('loc').innerText=d.oc.toFixed(1)+' A';"
              "document.getElementById('sru').value=d.rampup;"
              "document.getElementById('lru').innerText=d.rampup+' s';"
              "document.getElementById('srd').value=d.rampdown;"
              "document.getElementById('lrd').innerText=d.rampdown+' s';"
            "}"
          "}).catch(function(){});}"

        "function updI2(){"
          "fetch('/api/current').then(r=>r.json()).then(function(d){"
            "updI(d.iu,d.iv,d.iw);"
          "}).catch(function(){});}"

        "function updLog(){"
          "fetch('/api/log').then(r=>r.json()).then(function(d){"
            "if(d.lines&&d.lines.length>0)d.lines.forEach(function(l){addLog(l);});"
          "}).catch(function(){});}"

        "setInterval(updSt,2000);"
        "setInterval(updI2,600);"
        "setInterval(updLog,1000);"
        "updSt();updI2();updLog();"
        "</script>"
    ));
    server.client().stop();
}

void handleRoot()     { sendPage(); }
void handleNotFound() { server.sendHeader(F("Location"),F("/")); server.send(303); }

void handleApiStatus()
{
    String j="{\"run\":";    j+=pwm_running?"true":"false";
    j+=",\"flt\":";          j+=ipm_fault?"true":"false";
    j+=",\"mod\":";          j+=String(mod_index,2);
    j+=",\"freq\":";         j+=String(target_freq,1);
    j+=",\"oc\":";           j+=String(oc_limit_a,2);
    j+=",\"rampup\":";       j+=String(ramp_up_s);
    j+=",\"rampdown\":";     j+=String(ramp_down_s);
    j+=",\"msg\":\"";        j+=lastMsg; j+="\"}";
    server.send(200,F("application/json"),j);
}

void handleApiCurrent()
{
    String j="{\"iu\":"; j+=String(current_u,1);
    j+=",\"iv\":";       j+=String(current_v,1);
    j+=",\"iw\":";       j+=String(current_w,1);
    j+="}";
    server.send(200,F("application/json"),j);
}

void handleApiLog()
{
    String j="{\"lines\":[";
    if(logCount>0){
        uint8_t start=logCount<LOG_SIZE?0:logHead;
        uint8_t count=logCount<LOG_SIZE?logCount:LOG_SIZE;
        for(uint8_t i=0;i<count;i++){
            uint8_t idx=(start+i)%LOG_SIZE;
            if(i>0)j+=",";
            j+="\""; j+=logBuf[idx]; j+="\"";
        }
        logHead=0; logCount=0;
    }
    j+="]}";
    server.send(200,F("application/json"),j);
}

void handleClearLog(){logHead=0;logCount=0;server.send(200,F("text/plain"),F("OK"));}

void handleCmd()
{
    String v=server.arg(F("v")),resp="OK";
    if(v==F("toggle")){
        if(ipm_fault&&!pwm_running)     resp="Fault ativo!";
        else if(pwm_running){stm32.println(F("CMD:STOP")); lastMsg="STOP"; resp="Parando...";}
        else               {stm32.println(F("CMD:START"));lastMsg="START";resp="Ligando...";}
    }
    else if(v==F("resetfault")){
        ipm_fault=false;
        stm32.println(F("CMD:RESETFAULT"));
        lastMsg="Fault resetado"; resp="Fault resetado";
    }
    server.send(200,F("text/plain"),resp);
}

void handleSetParams()
{
    /* Frequência — enviada primeiro; STM32 recalcula MI automaticamente (V/f).
     * Rejeitada pelo STM32 com ERR:MOTOR_ON se motor estiver ligado. */
    if(server.hasArg(F("freq"))){
        float freq = constrain(server.arg(F("freq")).toFloat(), 10.0f, 60.0f);
        stm32.println("CMD:SET:FREQ:" + String(freq, 1));
        delay(80);
    }
    if(server.hasArg(F("oc"))){
        oc_limit_a = constrain(server.arg(F("oc")).toFloat(), 0.10f, 3.00f);
        stm32.println("CMD:SET:OCLIM:" + String(oc_limit_a, 2));
        delay(50);
    }
    if(server.hasArg(F("rampup"))){
        ramp_up_s = constrain(server.arg(F("rampup")).toInt(), 1, 30);
        stm32.println("CMD:SET:RAMPUP:" + String(ramp_up_s));
        delay(50);
    }
    if(server.hasArg(F("rampdown"))){
        ramp_down_s = constrain(server.arg(F("rampdown")).toInt(), 1, 30);
        stm32.println("CMD:SET:RAMPDOWN:" + String(ramp_down_s));
    }
    lastMsg = "Params OK";
    server.send(200, F("text/plain"), F("OK"));
}

void parseSTM32(const String& msg)
{
    if(!msg.length()) return;
    lastMsg=msg;
    addLog(msg);

    if(msg==F("STATUS:1"))         {pwm_running=true; ipm_fault=false;}
    if(msg==F("STATUS:0"))          pwm_running=false;
    if(msg==F("STATUS:STOPPING"))   pwm_running=true;
    if(msg==F("FAULT:1"))          {pwm_running=false;ipm_fault=true;}
    if(msg==F("FAULT:OC_PEAK"))    {pwm_running=false;ipm_fault=true;}
    if(msg==F("FAULT:OC_RMS"))     {pwm_running=false;ipm_fault=true;}
    if(msg==F("FAULT:OC"))         {pwm_running=false;ipm_fault=true;}
    if(msg==F("FAULT:0"))           ipm_fault=false;

    if(msg.startsWith(F("MOD:")))      mod_index   = msg.substring(4).toFloat();
    if(msg.startsWith(F("OCLIM:")))    oc_limit_a  = msg.substring(6).toFloat();
    if(msg.startsWith(F("RAMPUP:")))   ramp_up_s   = msg.substring(7).toInt();
    if(msg.startsWith(F("RAMPDOWN:"))) ramp_down_s = msg.substring(9).toInt();

    /* Resposta ao CMD:SET:FREQ — formato: "FREQ:30.0 MI:0.43"
     * toFloat() para na primeira parte não numérica (espaço) — extrai só a freq. */
    if(msg.startsWith(F("FREQ:")))
    {
        target_freq = msg.substring(5).toFloat();
        /* MI também é atualizado pelo STM32 via resposta; espera pelo prefixo MI: */
        int mi_pos = msg.indexOf(" MI:");
        if(mi_pos >= 0) mod_index = msg.substring(mi_pos + 4).toFloat();
    }

    /* Parse: "IU:123 IV:-45 IW:67" */
    if(msg.startsWith(F("IU:")))
    {
        int pu=msg.indexOf("IU:")+3;
        int pv=msg.indexOf(" IV:");
        int pw=msg.indexOf(" IW:");
        if(pu>=3) current_u=msg.substring(pu, pv>0?pv:msg.length()).toFloat();
        if(pv>=0) current_v=msg.substring(pv+4, pw>0?pw:msg.length()).toFloat();
        if(pw>=0) current_w=msg.substring(pw+4).toFloat();
    }
}

void readSTM32()
{
    while(stm32.available()){
        String msg=stm32.readStringUntil('\n');
        msg.trim();
        parseSTM32(msg);
    }
}

void requestStatus()
{
    if(millis()-lastStatus>=STATUS_MS){lastStatus=millis();stm32.println(F("CMD:STATUS"));}
}

void requestCurrent()
{
    if(millis()-lastCurrent>=CURRENT_MS){lastCurrent=millis();stm32.println(F("CMD:CURRENT"));}
}

void updateLED()
{
    unsigned long iv=ipm_fault?100UL:pwm_running?200UL:1000UL;
    if(millis()-lastLed>=iv){lastLed=millis();digitalWrite(LED_PIN,!digitalRead(LED_PIN));}
}

void setup()
{
    Serial.begin(115200); Serial.swap();
    Serial1.begin(115200); Serial1.println(F("\nInversor TCC v7.0 - V/f estrito"));
    pinMode(LED_PIN,OUTPUT); digitalWrite(LED_PIN,HIGH);

    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(AP_IP,AP_GATEWAY,AP_SUBNET);
    WiFi.softAP(AP_SSID,AP_PASSWORD);

    server.on(F("/"),            HTTP_GET,  handleRoot);
    server.on(F("/api/status"),  HTTP_GET,  handleApiStatus);
    server.on(F("/api/current"), HTTP_GET,  handleApiCurrent);
    server.on(F("/api/log"),     HTTP_GET,  handleApiLog);
    server.on(F("/cmd"),         HTTP_POST, handleCmd);
    server.on(F("/setparams"),   HTTP_POST, handleSetParams);
    server.on(F("/clearlog"),    HTTP_POST, handleClearLog);
    server.onNotFound(handleNotFound);
    server.begin();
    Serial1.println(F("OK"));
}

void loop()
{
    server.handleClient();
    readSTM32();
    requestStatus();
    requestCurrent();
    updateLED();
}
