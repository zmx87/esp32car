/* ============================================================================
 * WiFi 监控模块（2026-11-27）
 * ----------------------------------------------------------------------------
 * 功能：ESP32-CAM 连 WiFi 后开启 HTTP 服务，浏览器打开即可同时看到：
 *   1. 摄像头实时画面（MJPEG，来自 OV2640 当前帧转 JPEG）
 *   2. STM32 发来的循迹遥测（$T,raw,nw,err,servo,left,right,state,sign,conf*）
 *   3. 标志识别信息（ID/置信度）
 *
 * ★非阻塞设计：HTTP 服务用 WiFiServer 在 loop() 里轮询，绝不进入 while 死等；
 *   MJPEG 每帧用短超时发送，客户端断开立即回收，不影响 10Hz 识别主循环。
 * ★正式比赛不需要监控时，把主 ino 里的 WIFI_MONITOR_ENABLE 改 0 并重编译，
 *   本文件整段被条件编译排除，固件行为与比赛版完全一致。
 * ==========================================================================*/
#ifndef WIFI_MONITOR_H
#define WIFI_MONITOR_H

#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiServer.h>

/* ---------------- 可调参数 ---------------- */
/* 可连接多个 WiFi，按顺序自动尝试；旧 redspider1f 保留，新增 demoB。
 * 需要再加网络时只改这两个数组和 WM_AP_COUNT 即可。 */
#define WM_AP_COUNT          3
static const char *WM_SSIDS[WM_AP_COUNT] = { "demoBX",      "redspider1f", "demoB" };
static const char *WM_PASSS[WM_AP_COUNT] = { "18652905558", "999999999",   "18652905558" };
#define WM_HTTP_PORT         80
#define WM_STREAM_INTERVAL_MS 200     /* MJPEG 目标帧间隔(ms)，约 5fps，够看且不拖慢识别 */
#define WM_JPEG_QUALITY      12       /* 视频流 JPEG 质量，12 清晰/体积平衡 */
#define WM_CONNECT_TIMEOUT_MS 12000   /* WiFi 连接超时 */

/* ---------------- 遥测数据结构（由串口 $T 帧填充） ---------------- */
typedef struct
{
    uint8_t  raw;        /* 4路原始位，bit0=1号最左..bit3=4号最右；1=黑底 0=压白线 */
    uint8_t  nwhite;     /* 压白线路数 */
    int16_t  err;        /* 加权误差 -3..+3（负=线偏左需左转，正=线偏右需右转） */
    int16_t  servo;      /* 前轮舵机角度，90=中位，>90左，<90右 */
    int16_t  left;       /* 左轮 PWM */
    int16_t  right;      /* 右轮 PWM */
    uint8_t  state;      /* FSM 状态枚举 0..9 */
    uint8_t  sign;       /* 最近视觉 ID */
    uint8_t  conf;       /* 最近视觉置信度 */
    uint32_t lastMs;     /* 最近一帧到达的 millis() */
} WmTelemetry;

static WmTelemetry g_wmTele;

/* ---------------- 标志 / 状态名称表（供网页显示） ---------------- */
static const char *WmSignName(uint8_t id)
{
    static const char *n[] = {"无", "停止", "直行", "左转", "右转", "人行横道", "注意儿童", "禁止右转", "禁止左转"};
    return (id <= 8) ? n[id] : "未知";
}
static const char *WmStateName(uint8_t s)
{
    static const char *n[] = {"自检中", "循迹巡航", "直行通过", "即将左拐", "即将右拐",
                              "人行横道", "注意儿童减速", "停车", "丢线找线", "已完成"};
    return (s <= 9) ? n[s] : "未知";
}

/* ---------------- 遥测帧解析：$T,raw,nw,err,servo,l,r,state,sign,conf* ----------------
 * 由主 ino 的串口命令解析调用；返回 1 表示成功解析一帧。 */
static uint8_t WmParseTelemetry(const char *s)
{
    int raw, nw, err, servo, lft, rgt, st, sign, conf;
    if (strncmp(s, "$T,", 3) != 0) return 0;
    if (sscanf(s, "$T,%d,%d,%d,%d,%d,%d,%d,%d,%d*",
               &raw, &nw, &err, &servo, &lft, &rgt, &st, &sign, &conf) != 9) return 0;
    g_wmTele.raw    = (uint8_t)raw;
    g_wmTele.nwhite = (uint8_t)nw;
    g_wmTele.err    = (int16_t)err;
    g_wmTele.servo  = (int16_t)servo;
    g_wmTele.left   = (int16_t)lft;
    g_wmTele.right  = (int16_t)rgt;
    g_wmTele.state  = (uint8_t)st;
    g_wmTele.sign   = (uint8_t)sign;
    g_wmTele.conf   = (uint8_t)conf;
    g_wmTele.lastMs = millis();
    return 1;
}

/* ---------------- 当前识别信息（由主 ino 每次 ProcessFrame 后写入） ---------------- */
static uint8_t  g_wmSignId = 0;
static uint8_t  g_wmSignConf = 0;
static uint8_t  g_wmHasBox = 0;
static int      g_wmBx = 0, g_wmBy = 0, g_wmBw = 0, g_wmBh = 0;
static void WmSetSign(uint8_t id, uint8_t conf, uint8_t hasbox, int bx, int by, int bw, int bh)
{
    g_wmSignId = id; g_wmSignConf = conf; g_wmHasBox = hasbox;
    g_wmBx = bx; g_wmBy = by; g_wmBw = bw; g_wmBh = bh;
}

/* ---------------- 最新 JPEG 视频帧（主循环用 frame2jpg 生成，HTTP task 发送） ---------------- */
static uint8_t  *g_wmJpeg = NULL;
static size_t    g_wmJpegLen = 0;
static volatile uint32_t g_wmJpegSeq = 0;   /* 每次刷新 +1，客户端据此判断是否有新帧 */

/* 由主循环调用：把当前摄像头帧转成 JPEG 存全局缓冲。
 * 注意：传入的 fb 由调用方负责 return；这里只读取并转换。 */
static void WmUpdateJpeg(camera_fb_t *fb)
{
    if (fb == NULL) return;
    uint8_t *out = NULL;
    size_t outLen = 0;
    if (!fmt2jpg(fb->buf, fb->len, fb->width, fb->height,
                 PIXFORMAT_RGB565, WM_JPEG_QUALITY, &out, &outLen))
    {
        return;
    }
    if (out == NULL || outLen == 0) { if (out) free(out); return; }
    if (g_wmJpeg) free(g_wmJpeg);
    g_wmJpeg = out;
    g_wmJpegLen = outLen;
    g_wmJpegSeq++;
}

/* ---------------- HTTP 服务 ---------------- */
static WiFiServer g_wmServer(WM_HTTP_PORT);
static WiFiClient g_wmClient;           /* 当前 MJPEG 长连接客户端 */
static uint32_t   g_wmStreamLastMs = 0;
static uint32_t   g_wmJpegLastSent = 0;

/* 监控网页 HTML（内嵌，无需外部文件） */
static const char WM_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>竞赛小车实时监控</title>
<style>
  :root{--bg:#0e1117;--card:#181d27;--line:#2b3240;--txt:#e6edf3;--dim:#8b98a8;--ok:#3fb950;--warn:#d29922;--bad:#f85149;--hi:#58a6ff}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--txt);font-family:-apple-system,"Microsoft YaHei",sans-serif;padding:14px}
  h1{font-size:19px;margin:0 0 12px;color:var(--hi)}
  .wrap{display:grid;grid-template-columns:minmax(320px,1.1fr) minmax(320px,1fr);gap:14px;max-width:1200px}
  .card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px;margin-bottom:12px}
  .card h2{font-size:14px;margin:0 0 10px;color:var(--dim);font-weight:600}
  #cam{width:100%;border-radius:6px;background:#000;display:block;aspect-ratio:4/3;object-fit:contain}
  .sensors{display:flex;gap:8px;justify-content:center;margin:6px 0}
  .sen{flex:1;text-align:center;padding:12px 4px;border-radius:8px;border:2px solid var(--line);font-size:13px;transition:.15s}
  .sen .no{font-weight:700;font-size:15px}
  .sen .st{font-size:11px;color:var(--dim);margin-top:3px}
  .sen.white{background:#12331c;border-color:var(--ok)}
  .sen.white .st{color:var(--ok)}
  .sen.black{background:#2a1214;border-color:var(--bad)}
  .sen.black .st{color:var(--bad)}
  .row{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px dashed var(--line);font-size:13px}
  .row:last-child{border:none}
  .row .v{font-weight:700;color:var(--hi)}
  .state{font-size:22px;font-weight:800;text-align:center;padding:12px;border-radius:8px;background:#12263a;color:var(--hi)}
  .state.turn{background:#3a2a12;color:var(--warn)}
  .state.stop{background:#3a1414;color:var(--bad)}
  .signbig{font-size:36px;font-weight:800;text-align:center;padding:22px 8px;border-radius:10px;background:#2a1214;color:var(--bad);letter-spacing:2px}
  .signbig.hit{background:#12331c;color:var(--ok)}
  .small{font-size:11px;color:var(--dim);margin-top:8px}
  @media(max-width:760px){.wrap{grid-template-columns:1fr}}
</style>
</head>
<body>
<h1>竞赛小车实时监控 <span id="conn" style="font-size:12px;color:var(--dim)">连接中…</span></h1>
<div class="wrap">
  <div>
    <div class="card"><h2>摄像头画面</h2><img id="cam" src="/stream" alt="摄像头画面"></div>
    <div class="card"><h2>循迹探头（1=最左 / 4=最右）</h2>
      <div class="sensors">
        <div class="sen" id="s0"><div class="no">1号</div><div class="st">—</div></div>
        <div class="sen" id="s1"><div class="no">2号</div><div class="st">—</div></div>
        <div class="sen" id="s2"><div class="no">3号</div><div class="st">—</div></div>
        <div class="sen" id="s3"><div class="no">4号</div><div class="st">—</div></div>
      </div>
      <div class="small">绿色=压白线，红色=黑底。小车沿白线行驶。</div>
    </div>
    <div class="card"><h2>识别到的标志</h2>
      <div class="signbig" id="sign">未识别到标志</div>
      <div class="small">仅显示连续多帧确认后的稳定结果；无标志时显示"未识别到标志"。</div>
    </div>
  </div>
  <div>
    <div class="card"><h2>小车当前状态</h2><div class="state" id="state">—</div></div>
    <div class="card"><h2>循迹决策</h2>
      <div class="row"><span>压白线路数</span><span class="v" id="nw">—</span></div>
      <div class="row"><span>偏差 error</span><span class="v" id="err">—</span></div>
      <div class="row"><span>建议走向</span><span class="v" id="advice">—</span></div>
      <div class="row"><span>前轮舵机</span><span class="v" id="servo">—</span></div>
      <div class="row"><span>左轮 / 右轮</span><span class="v" id="wheels">—</span></div>
    </div>
    <div class="card"><h2>数据时效</h2>
      <div class="row"><span>遥测帧年龄</span><span class="v" id="age">—</span></div>
      <div class="small">数据每 100ms 刷新一次。若显示“超时”，检查 ESP32 与 STM32 的 4pin 是否插好。</div>
    </div>
  </div>
</div>
<script>
const $=id=>document.getElementById(id);
async function refresh(){
  try{
    const r=await fetch('/status',{cache:'no-store'});
    const d=await r.json();
    $('conn').textContent='● 已连接'; $('conn').style.color='#3fb950';
    // 探头：raw bit=1 表示黑底，bit=0 表示压白线
    for(let i=0;i<4;i++){
      const el=$('s'+i); const isWhite=((d.raw>>i)&1)===0;
      el.className='sen '+(isWhite?'white':'black');
      el.querySelector('.st').textContent=isWhite?'压白线':'黑底';
    }
    $('nw').textContent=d.nw+' / 4';
    $('err').textContent=(d.err>0?'+':'')+d.err;
    let adv=d.err<0?'← 左转纠偏':(d.err>0?'右转纠偏 →':'直行（居中）');
    if(d.nw===0) adv='全黑！找线中';
    else if(d.nw===4) adv='四路全白（路口）';
    $('advice').textContent=adv;
    $('servo').textContent=d.servo+'°';
    $('wheels').textContent=d.left+' / '+d.right;
    // 状态
    const st=$('state'); st.textContent=d.stateName;
    st.className='state'+(d.state===7||d.state===9?' stop':(d.state===3||d.state===4||d.state===8?' turn':''));
    // 识别：只显示稳定标志，不显示置信度/红框
    const hasSign=(d.sign>0 && d.signName && d.signName!=='无');
    $('sign').textContent=hasSign?d.signName:'未识别到标志';
    $('sign').className='signbig'+(hasSign?' hit':'');
    $('age').textContent=d.age+' ms';
  }catch(e){ $('conn').textContent='○ 断开'; $('conn').style.color='#f85149'; }
}
setInterval(refresh,250); refresh();
</script>
</body>
</html>
)HTML";

/* JSON 状态输出（先构造到固定缓冲，避免堆碎片） */
static char g_wmJson[640];
static void WmBuildJson(void)
{
    uint32_t age = millis() - g_wmTele.lastMs;
    snprintf(g_wmJson, sizeof(g_wmJson),
        "{\"raw\":%u,\"nw\":%u,\"err\":%d,\"servo\":%d,\"left\":%d,\"right\":%d,"
        "\"state\":%u,\"stateName\":\"%s\",\"sign\":%u,\"signName\":\"%s\",\"conf\":%u,"
        "\"hasbox\":%u,\"bx\":%d,\"by\":%d,\"bw\":%d,\"bh\":%d,\"age\":%u}",
        (unsigned)g_wmTele.raw, (unsigned)g_wmTele.nwhite, (int)g_wmTele.err,
        (int)g_wmTele.servo, (int)g_wmTele.left, (int)g_wmTele.right,
        (unsigned)g_wmTele.state, WmStateName(g_wmTele.state),
        (unsigned)g_wmSignId, WmSignName(g_wmSignId), (unsigned)g_wmSignConf,
        (unsigned)g_wmHasBox, g_wmBx, g_wmBy, g_wmBw, g_wmBh, (unsigned)age);
}

/* 从客户端读一行 HTTP 请求，短超时不阻塞 */
static int WmReadRequest(WiFiClient &c, char *buf, size_t bufsz)
{
    size_t n = 0;
    uint32_t start = millis();
    while (c.connected() && n < bufsz - 1 && (millis() - start) < 300)
    {
        if (c.available())
        {
            int ch = c.read();
            if (ch == '\n') { buf[n] = 0; return (int)n; }
            if (ch != '\r' && ch >= 0) buf[n++] = (char)ch;
        }
        else delay(1);
    }
    buf[n] = 0;
    return (int)n;
}

/* 非阻塞 HTTP 轮询：在 loop() 每轮调用一次 */
static void WmHttpPoll(void)
{
    /* 1) 已有 MJPEG 长连接：按间隔推一帧 */
    if (g_wmClient && g_wmClient.connected())
    {
        uint32_t now = millis();
        uint32_t seq = g_wmJpegSeq;
        if ((now - g_wmStreamLastMs) >= WM_STREAM_INTERVAL_MS && seq != g_wmJpegLastSent && g_wmJpeg)
        {
            g_wmStreamLastMs = now;
            g_wmJpegLastSent = seq;
            g_wmClient.print("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ");
            g_wmClient.print((unsigned)g_wmJpegLen);
            g_wmClient.print("\r\n\r\n");
            g_wmClient.write(g_wmJpeg, g_wmJpegLen);
            g_wmClient.print("\r\n");
        }
    }
    else if (g_wmClient)
    {
        g_wmClient.stop();   /* 客户端已断开，回收 */
    }

    /* 2) 新连接 */
    WiFiClient nc = g_wmServer.available();
    if (!nc) return;
    char req[256];
    WmReadRequest(nc, req, sizeof(req));
    // 消耗掉剩余请求头
    nc.setTimeout(5);
    while (nc.available()) { nc.read(); }

    if (strstr(req, "GET /stream") != NULL)
    {
        nc.print("HTTP/1.1 200 OK\r\n");
        nc.print("Content-Type: multipart/x-mixed-replace; boundary=frame\r\n");
        nc.print("Access-Control-Allow-Origin: *\r\n");
        nc.print("Cache-Control: no-cache\r\n\r\n");
        g_wmClient = nc;                 /* 保存为长连接 */
        g_wmStreamLastMs = 0;
        g_wmJpegLastSent = g_wmJpegSeq - 1;  /* 立刻推第一帧 */
    }
    else if (strstr(req, "GET /status") != NULL)
    {
        WmBuildJson();
        nc.print("HTTP/1.1 200 OK\r\n");
        nc.print("Content-Type: application/json\r\n");
        nc.print("Access-Control-Allow-Origin: *\r\n");
        nc.print("Cache-Control: no-cache\r\n");
        nc.print("Content-Length: "); nc.print((unsigned)strlen(g_wmJson)); nc.print("\r\n\r\n");
        nc.print(g_wmJson);
        nc.stop();
    }
    else
    {
        nc.print("HTTP/1.1 200 OK\r\n");
        nc.print("Content-Type: text/html; charset=utf-8\r\n");
        nc.print("Cache-Control: no-cache\r\n");
        nc.print("Content-Length: "); nc.print((unsigned)strlen_P(WM_HTML)); nc.print("\r\n\r\n");
        nc.print(WM_HTML);
        nc.stop();
    }
}

/* ---------------- WiFi 初始化 ---------------- */
static bool WmInit(void)
{
    memset(&g_wmTele, 0, sizeof(g_wmTele));
    g_wmTele.servo = 90;
    WiFi.mode(WIFI_STA);

    for (int i = 0; i < WM_AP_COUNT; i++)
    {
        if (i > 0)
        {
            WiFi.disconnect(true);   /* 清掉上一次的连接状态/凭据再试下一个 */
            delay(200);
        }
        WiFi.begin(WM_SSIDS[i], WM_PASSS[i]);
        Serial.printf("[WIFI] connecting %s", WM_SSIDS[i]);
        uint32_t start = millis();
        while (WiFi.status() != WL_CONNECTED && (millis() - start) < WM_CONNECT_TIMEOUT_MS)
        {
            delay(250);
            Serial.print(".");
        }
        if (WiFi.status() == WL_CONNECTED)
        {
            g_wmServer.begin();
            g_wmServer.setNoDelay(true);
            Serial.printf("\r\n[WIFI] OK  %s  IP=http://%s/\r\n",
                          WM_SSIDS[i], WiFi.localIP().toString().c_str());
            return true;
        }
        Serial.printf("\r\n[WIFI] %s failed, trying next AP...\r\n", WM_SSIDS[i]);
    }

    Serial.println("[WIFI] FAILED - monitor disabled, recognition continues.");
    return false;
}

#endif /* WIFI_MONITOR_H */
