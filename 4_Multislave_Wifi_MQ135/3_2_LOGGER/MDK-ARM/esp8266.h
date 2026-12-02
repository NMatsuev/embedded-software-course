#ifndef ESP8266_H
#define ESP8266_H

#include "main.h"
#include <stdint.h>

/* ESP-01 is connected to USART3: PB10 = TX (-> module RX), PB11 = RX (<- module TX) */
#define ESP_UART            (&huart3)
#define ESP_RX_SIZE         1024U           /* must be a power of two */

/* 1 = mirror everything received from the ESP to the USART2 console (debugging only) */
#ifndef ESP_DEBUG
#define ESP_DEBUG           0
#endif

typedef enum {
    ESP_OK = 0,
    ESP_ERR_TIMEOUT,        /* module / server did not answer in time */
    ESP_ERR_FAIL,           /* module returned ERROR, or connect / send failed */
    ESP_ERR_HTTP            /* server answered, but the status code is not 2xx */
} esp_status_t;

extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart2;           /* debug console (ST-Link VCP), used if ESP_DEBUG=1 */

void         ESP_Init(void);                              /* enable the RXNE interrupt */
void         ESP_OnRxByte(uint8_t b);                     /* call from USART3_IRQHandler */
void         ESP_Yield(void);                             /* weak hook: called while waiting for the module;
                                                             override it to keep the rest of the program running */

esp_status_t ESP_Cmd(const char *cmd, const char *ok, uint32_t timeout_ms);  /* raw AT command */
esp_status_t ESP_Reset(void);
esp_status_t ESP_WifiConnect(const char *ssid, const char *pwd);
int          ESP_WifiError(void);   /* +CWJAP code after a failure: 1 timeout, 2 password, 3 AP not found, 4 failed */
esp_status_t ESP_TcpOpen(const char *host, uint16_t port);
void         ESP_TcpClose(void);

/* HTTP POST <path> with a JSON body (Content-Type: application/json), plain HTTP.
 * http_code (may be NULL) receives the server status code, 0 if there was no reply. */
esp_status_t ESP_HttpPost(const char *host, uint16_t port, const char *path,
                          const char *json, int *http_code);
esp_status_t ESP_TlsOpen(const char *host, uint16_t port);   /* AT+CIPSTART="SSL" */

/* ???????? ?????? ????? SMTP-over-TLS (Gmail: smtp.gmail.com:465, ?????? ??????????).
 * ???? ?????? ASCII. ???? ????? ????? ?? ~1.2 ??, ?????? ????????? "\r\n". */
esp_status_t ESP_SendMail(const char *host, uint16_t port,
                          const char *user, const char *app_pass,
                          const char *to, const char *subject, const char *body);
int ESP_MailStep(void);   /* ?? ????? ???? SMTP ???????????? (??? ???????) */

#endif