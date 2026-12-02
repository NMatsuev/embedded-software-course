#include "esp8266.h"
#include <stdio.h>
#include <string.h>

static volatile uint8_t  esp_rx[ESP_RX_SIZE];
static volatile uint16_t esp_head = 0, esp_tail = 0;

/* Sliding window of the last received characters; we search it for "OK", ">", "HTTP/1.1 200", ... */
static char     win[256];
static uint16_t win_len = 0;

/* Called from every wait loop below. The default does nothing; the application overrides it
 * (e.g. to keep receiving the RS-485 frames while a slow Wi-Fi command is running). */
__weak void ESP_Yield(void) { }

void ESP_Init(void)
{
    esp_head = esp_tail = 0;
    __HAL_UART_ENABLE_IT(ESP_UART, UART_IT_RXNE);
}

void ESP_OnRxByte(uint8_t b)
{
    uint16_t next = (uint16_t)((esp_head + 1U) & (ESP_RX_SIZE - 1U));
    if (next != esp_tail) { esp_rx[esp_head] = b; esp_head = next; }
}

/* --- receive -------------------------------------------------------------- */

static void win_clear(void) { win_len = 0; win[0] = 0; }

static void pump(void)
{
    while (esp_tail != esp_head)
    {
        uint8_t b = esp_rx[esp_tail];
        esp_tail = (uint16_t)((esp_tail + 1U) & (ESP_RX_SIZE - 1U));
        if (win_len >= sizeof(win) - 1U)
        {   /* slide the window */
            memmove(win, win + 128, win_len - 128U);
            win_len -= 128U;
        }
#if ESP_DEBUG
        /* printable characters only: after AT+RST the module prints garbage at 74880 baud */
        if ((b >= 0x20 && b < 0x7F) || b == '\r' || b == '\n')
            HAL_UART_Transmit(&huart2, &b, 1, 10);
#endif
        if (b == 0) b = '.';               /* a NUL byte would truncate the string for strstr() */
        win[win_len++] = (char)b;
        win[win_len] = 0;
    }
}

/* Wait for one of two substrings. Returns 1/2 = which one was found, 0 = timeout.
 * If the second one is "ERROR", "FAIL" counts as an error too (AT+CWJAP answers "FAIL"). */
static int wait_for(const char *a, const char *b, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do {
        pump();
        ESP_Yield();
        if (a && strstr(win, a)) return 1;
        if (b && (strstr(win, b) || (strcmp(b, "ERROR") == 0 && strstr(win, "FAIL")))) return 2;
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0;
}

static void tx(const char *s)
{
    HAL_UART_Transmit(ESP_UART, (uint8_t *)s, (uint16_t)strlen(s), 1000);
}

static esp_status_t at(const char *cmd, const char *ok, uint32_t timeout_ms)
{
    win_clear();
    tx(cmd);
    tx("\r\n");
    int r = wait_for(ok, "ERROR", timeout_ms);
    return (r == 1) ? ESP_OK : (r == 2 ? ESP_ERR_FAIL : ESP_ERR_TIMEOUT);
}

esp_status_t ESP_Cmd(const char *cmd, const char *ok, uint32_t timeout_ms)
{
    return at(cmd, ok, timeout_ms);
}

/* --- Wi-Fi / TCP ---------------------------------------------------------- */

esp_status_t ESP_Reset(void)
{
    esp_status_t s = at("AT+RST", "ready", 5000);
    HAL_Delay(500);
    esp_status_t e = at("ATE0", "OK", 1000);       /* echo off */
    return (s != ESP_OK) ? s : e;
}

static int wifi_err = 0;

int ESP_WifiError(void) { return wifi_err; }

esp_status_t ESP_WifiConnect(const char *ssid, const char *pwd)
{
    char cmd[128];
    esp_status_t s;

    wifi_err = 0;

    if ((s = at("AT", "OK", 1000)) != ESP_OK)           return s;
    if ((s = at("AT+CWMODE=1", "OK", 1000)) != ESP_OK)  return s;   /* station mode */
    snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, pwd);
    if ((s = at(cmd, "OK", 20000)) != ESP_OK)
    {
        const char *p = strstr(win, "+CWJAP:");            /* "+CWJAP:3" -> 3 */
        if (p && p[7] >= '0' && p[7] <= '9') wifi_err = p[7] - '0';
        return s;
    }
    return at("AT+CIPMUX=0", "OK", 1000);                            /* single connection */
}

esp_status_t ESP_TcpOpen(const char *host, uint16_t port)
{
    char cmd[96];
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%u", host, (unsigned)port);
    return at(cmd, "OK", 10000);
}

void ESP_TcpClose(void) { (void)at("AT+CIPCLOSE", "OK", 2000); }

/* Send one chunk of data with AT+CIPSEND (up to 2048 bytes at a time) */
static esp_status_t tcp_send(const char *data)
{
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u", (unsigned)strlen(data));
    win_clear();
    tx(cmd); tx("\r\n");
    if (wait_for(">", "ERROR", 2000) != 1) return ESP_ERR_FAIL;
    win_clear();
    tx(data);
    return (wait_for("SEND OK", "ERROR", 5000) == 1) ? ESP_OK : ESP_ERR_FAIL;
}

/* --- HTTP ----------------------------------------------------------------- */

/* Wait for the status line "HTTP/1.x NNN" and return NNN (0 = not received). */
static int http_status(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do {
        pump();
        ESP_Yield();
        const char *p = strstr(win, "HTTP/1.");
        if (p && strlen(p) >= 12U &&
            p[9] >= '0' && p[9] <= '9' && p[10] >= '0' && p[10] <= '9' &&
            p[11] >= '0' && p[11] <= '9')
        {
            return (p[9] - '0') * 100 + (p[10] - '0') * 10 + (p[11] - '0');
        }
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0;
}

esp_status_t ESP_HttpPost(const char *host, uint16_t port, const char *path,
                          const char *json, int *http_code)
{
    char req[400];
    esp_status_t s;
    int st;

    if (http_code) *http_code = 0;

    int n = snprintf(req, sizeof(req),
                     "POST %s HTTP/1.1\r\n"
                     "Host: %s:%u\r\n"
                     "Content-Type: application/json\r\n"
                     "Content-Length: %u\r\n"
                     "Connection: close\r\n"
                     "\r\n"
                     "%s",
                     path, host, (unsigned)port, (unsigned)strlen(json), json);
    if (n <= 0 || n >= (int)sizeof(req)) return ESP_ERR_FAIL;       /* does not fit the buffer */

    if ((s = ESP_TcpOpen(host, port)) != ESP_OK) return s;
    if ((s = tcp_send(req)) != ESP_OK) goto out;

    st = http_status(8000);                      /* reply arrives as "+IPD,n:HTTP/1.1 200 OK..." */
    if (http_code) *http_code = st;
    if (st == 0)                    s = ESP_ERR_TIMEOUT;
    else if (st >= 200 && st < 300) s = ESP_OK;
    else                            s = ESP_ERR_HTTP;
out:
    ESP_TcpClose();
    return s;
}

/* --- SMTP (Gmail, ???? 465, implicit TLS) --------------------------------- */

static int mail_step = 0;
int ESP_MailStep(void) { return mail_step; }

esp_status_t ESP_TlsOpen(const char *host, uint16_t port)
{
    char cmd[96];
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"SSL\",\"%s\",%u", host, (unsigned)port);
    return at(cmd, "OK", 15000);                    /* TLS-??????????? ????????? */
}

static void b64(const char *in, char *out)
{
    static const char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t n = strlen(in), i;
    for (i = 0; i + 2 < n; i += 3)
    {
        uint32_t v = ((uint32_t)(uint8_t)in[i] << 16) | ((uint32_t)(uint8_t)in[i+1] << 8) | (uint8_t)in[i+2];
        *out++ = t[v >> 18]; *out++ = t[(v >> 12) & 63]; *out++ = t[(v >> 6) & 63]; *out++ = t[v & 63];
    }
    if (n - i == 1)
    {
        uint32_t v = (uint32_t)(uint8_t)in[i] << 16;
        *out++ = t[v >> 18]; *out++ = t[(v >> 12) & 63]; *out++ = '='; *out++ = '=';
    }
    else if (n - i == 2)
    {
        uint32_t v = ((uint32_t)(uint8_t)in[i] << 16) | ((uint32_t)(uint8_t)in[i+1] << 8);
        *out++ = t[v >> 18]; *out++ = t[(v >> 12) & 63]; *out++ = t[(v >> 6) & 63]; *out++ = '=';
    }
    *out = 0;
}

/* ???? ????? ???????, ?????? ???????? ?????????? ? ???? (????? "\n" ??? ":" ?? "+IPD,n:").
 * 1 = ?????? ????????? ???, 2 = ?????? 4xx/5xx, 0 = ???????. */
static int smtp_wait(const char *code, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do {
        pump();
        ESP_Yield();
        for (const char *p = win + 1; *p; p++)
        {
            if (p[-1] != '\n' && p[-1] != ':') continue;
            if (p[3] != ' ' && p[3] != '-') continue;
            if (strncmp(p, code, 3) == 0 && p[3] == ' ') return 1;
            if ((p[0] == '4' || p[0] == '5') &&
                p[1] >= '0' && p[1] <= '9' && p[2] >= '0' && p[2] <= '9') return 2;
        }
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0;
}

static int smtp_cmd(const char *line, const char *code, uint32_t timeout_ms)
{
    if (tcp_send(line) != ESP_OK) return 0;
    return smtp_wait(code, timeout_ms) == 1;
}

esp_status_t ESP_SendMail(const char *host, uint16_t port,
                          const char *user, const char *app_pass,
                          const char *to, const char *subject, const char *body)
{
    char line[160];
    char enc[100];
    char msg[1300];
    esp_status_t s = ESP_ERR_FAIL;

    mail_step = 1;
    int n = snprintf(msg, sizeof(msg),
                     "From: <%s>\r\n"
                     "To: <%s>\r\n"
                     "Subject: %s\r\n"
                     "MIME-Version: 1.0\r\n"
                     "Content-Type: text/plain; charset=UTF-8\r\n"
                     "\r\n"
                     "%s\r\n.\r\n", user, to, subject, body);
    if (n <= 0 || n >= (int)sizeof(msg)) return ESP_ERR_FAIL;          /* ?????? ?? ?????? */

    (void)at("AT+CIPSSLSIZE=4096", "OK", 1000);     /* ????? ?????? ?????????; ?? ????? ?????? ERROR - ?? ??????? */

    mail_step = 2;
    if ((s = ESP_TlsOpen(host, port)) != ESP_OK) return s;

    s = ESP_ERR_FAIL;
    mail_step = 3;  if (smtp_wait("220", 10000) != 1)                      goto out;
    mail_step = 4;  if (!smtp_cmd("EHLO stm32\r\n", "250", 5000))          goto out;
    mail_step = 5;  if (!smtp_cmd("AUTH LOGIN\r\n", "334", 5000))          goto out;

    mail_step = 6;  b64(user, enc);
                    snprintf(line, sizeof(line), "%s\r\n", enc);
                    if (!smtp_cmd(line, "334", 5000))                      goto out;

    mail_step = 7;  b64(app_pass, enc);
                    snprintf(line, sizeof(line), "%s\r\n", enc);
                    if (!smtp_cmd(line, "235", 10000))                     goto out;   /* ???????? ?????? = 535 */

    mail_step = 8;  snprintf(line, sizeof(line), "MAIL FROM:<%s>\r\n", user);
                    if (!smtp_cmd(line, "250", 5000))                      goto out;

    mail_step = 9;  snprintf(line, sizeof(line), "RCPT TO:<%s>\r\n", to);
                    if (!smtp_cmd(line, "250", 5000))                      goto out;

    mail_step = 10; if (!smtp_cmd("DATA\r\n", "354", 5000))                goto out;
    mail_step = 11; if (!smtp_cmd(msg, "250", 15000))                      goto out;

    mail_step = 0;
    s = ESP_OK;
    (void)tcp_send("QUIT\r\n");
out:
    ESP_TcpClose();
    return s;
}