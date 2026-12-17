#include "uart_protocol.h"

#include <pthread.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

static uart_stream_parser_t g_parser;
static int g_parser_initialized = 0;
static int g_last_parse_error = 0;
static pthread_mutex_t g_debug_lock = PTHREAD_MUTEX_INITIALIZER;
static uart_debug_snapshot_t g_debug_snapshot;
static pthread_mutex_t g_log_lock = PTHREAD_MUTEX_INITIALIZER;
static FILE *g_uart_log_fp = NULL;

static void uart_log_format_timestamp(char *out, size_t out_sz)
{
    struct timespec ts;
    struct tm tm_now;
    size_t len;
    unsigned int millis = 0U;

    if ((out == NULL) || (out_sz == 0U)) {
        return;
    }

    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
        out[0] = '\0';
        return;
    }

    millis = (unsigned int)(ts.tv_nsec / 1000000L);
    if (millis > 999U) {
        millis = 999U;
    }
#if defined(_POSIX_THREAD_SAFE_FUNCTIONS)
    if (localtime_r(&ts.tv_sec, &tm_now) == NULL) {
        out[0] = '\0';
        return;
    }
#else
    {
        struct tm *tm_ptr = localtime(&ts.tv_sec);
        if (tm_ptr == NULL) {
            out[0] = '\0';
            return;
        }
        tm_now = *tm_ptr;
    }
#endif

    len = strftime(out, out_sz, "%Y-%m-%d %H:%M:%S", &tm_now);
    if ((len == 0U) || (len >= out_sz)) {
        out[0] = '\0';
        return;
    }

    (void)snprintf(out + len, out_sz - len, ".%03u", millis);
}

static void uart_log_frame(const char *direction,
                           const uint8_t frame[UART_FRAME_LEN],
                           int status,
                           int parse_error)
{
    char timestamp[32];

    if ((direction == NULL) || (frame == NULL)) {
        return;
    }

    (void)pthread_mutex_lock(&g_log_lock);
    if (g_uart_log_fp == NULL) {
        (void)pthread_mutex_unlock(&g_log_lock);
        return;
    }

    uart_log_format_timestamp(timestamp, sizeof(timestamp));
    (void)fprintf(g_uart_log_fp,
                  "[%s] %s id=%u value=%u frame=%02X %02X %02X %02X %02X status=%d parse_error=%d\n",
                  timestamp[0] != '\0' ? timestamp : "unknown-time",
                  direction,
                  (unsigned)frame[1],
                  (unsigned)frame[2],
                  (unsigned)frame[0],
                  (unsigned)frame[1],
                  (unsigned)frame[2],
                  (unsigned)frame[3],
                  (unsigned)frame[4],
                  status,
                  parse_error);
    (void)fflush(g_uart_log_fp);
    (void)pthread_mutex_unlock(&g_log_lock);
}

static void uart_log_rx_error_frame(const uart_stream_parser_t *parser, uint8_t end_byte, int parse_error)
{
    uint8_t frame[UART_FRAME_LEN];

    if (parser == NULL) {
        return;
    }

    frame[0] = UART_START_BYTE;
    frame[1] = parser->id;
    frame[2] = parser->value;
    frame[3] = parser->crc;
    frame[4] = end_byte;
    uart_log_frame("RX", frame, -1, parse_error);
}

static void uart_debug_record_tx(const uint8_t frame[UART_FRAME_LEN], int status)
{
    if (frame == NULL) {
        return;
    }

    (void)pthread_mutex_lock(&g_debug_lock);
    g_debug_snapshot.tx_valid = 1u;
    g_debug_snapshot.tx_id = frame[1];
    g_debug_snapshot.tx_value = frame[2];
    (void)memcpy(g_debug_snapshot.tx_frame, frame, UART_FRAME_LEN);
    g_debug_snapshot.tx_status = status;
    g_debug_snapshot.tx_seq++;
    (void)pthread_mutex_unlock(&g_debug_lock);
    uart_log_frame("TX", frame, status, 0);
}

static void uart_debug_record_rx_success(uint8_t id, uint8_t value)
{
    uint8_t frame[UART_FRAME_LEN];

    uart_build_frame(id, value, frame);

    (void)pthread_mutex_lock(&g_debug_lock);
    g_debug_snapshot.rx_valid = 1u;
    g_debug_snapshot.rx_id = id;
    g_debug_snapshot.rx_value = value;
    (void)memcpy(g_debug_snapshot.rx_frame, frame, UART_FRAME_LEN);
    g_debug_snapshot.rx_status = 1;
    g_debug_snapshot.rx_parse_error = 0;
    g_debug_snapshot.rx_seq++;
    (void)pthread_mutex_unlock(&g_debug_lock);
    uart_log_frame("RX", frame, 1, 0);
}

static void uart_debug_record_rx_error(const uart_stream_parser_t *parser, uint8_t end_byte, int status, int parse_error)
{
    (void)pthread_mutex_lock(&g_debug_lock);
    g_debug_snapshot.rx_status = status;
    g_debug_snapshot.rx_parse_error = parse_error;
    g_debug_snapshot.rx_seq++;
    (void)pthread_mutex_unlock(&g_debug_lock);
    uart_log_rx_error_frame(parser, end_byte, parse_error);
}

uint8_t uart_calc_crc(uint8_t id, uint8_t value)
{
    return (uint8_t)(id ^ value);
}

void uart_build_frame(uint8_t id, uint8_t value, uint8_t frame[UART_FRAME_LEN])
{
    frame[0] = UART_START_BYTE;
    frame[1] = id;
    frame[2] = value;
    frame[3] = uart_calc_crc(id, value);
    frame[4] = UART_END_BYTE;
}

int uart_decode_frame(const uint8_t frame[UART_FRAME_LEN], uint8_t *id, uint8_t *value)
{
    if ((frame == NULL) || (id == NULL) || (value == NULL))
    {
        return -10;
    }
    if (frame[0] != UART_START_BYTE)
    {
        return -1;
    }
    if (frame[4] != UART_END_BYTE)
    {
        return -2;
    }
    if (frame[3] != uart_calc_crc(frame[1], frame[2]))
    {
        return -3;
    }
    *id = frame[1];
    *value = frame[2];
    return 0;
}

void uart_stream_parser_init(uart_stream_parser_t *parser)
{
    if (parser != NULL)
    {
        memset(parser, 0, sizeof(*parser));
        parser->state = UART_PARSE_WAIT_START;
    }
}

int uart_stream_parser_feed(uart_stream_parser_t *parser, uint8_t byte, uint8_t *id, uint8_t *value, int *error_code)
{
    if (parser == NULL)
    {
        return -1;
    }

    if (error_code != NULL)
    {
        *error_code = 0;
    }

    switch (parser->state)
    {
    case UART_PARSE_WAIT_START:
        if (byte == UART_START_BYTE)
        {
            parser->state = UART_PARSE_READ_ID;
        }
        break;
    case UART_PARSE_READ_ID:
        parser->id = byte;
        parser->state = UART_PARSE_READ_VALUE;
        break;
    case UART_PARSE_READ_VALUE:
        parser->value = byte;
        parser->state = UART_PARSE_READ_CRC;
        break;
    case UART_PARSE_READ_CRC:
        parser->crc = byte;
        parser->state = UART_PARSE_READ_END;
        break;
    case UART_PARSE_READ_END:
        parser->state = UART_PARSE_WAIT_START;
        if (byte != UART_END_BYTE)
        {
            if (error_code != NULL) *error_code = -2;
            return -1;
        }
        if (parser->crc != uart_calc_crc(parser->id, parser->value))
        {
            if (error_code != NULL) *error_code = -3;
            return -1;
        }
        if (id != NULL) *id = parser->id;
        if (value != NULL) *value = parser->value;
        return 1;
    default:
        parser->state = UART_PARSE_WAIT_START;
        if (error_code != NULL) *error_code = -99;
        return -1;
    }

    return 0;
}

int uart_send_control(uart_t *uart, uint8_t id, uint8_t value)
{
    uint8_t frame[UART_FRAME_LEN];
    int rc;

    uart_build_frame(id, value, frame);
    rc = uart_write(uart, frame, UART_FRAME_LEN);
    uart_debug_record_tx(frame, rc);
    return rc;
}

int uart_read_and_parse(uart_t *uart, uint8_t *id, uint8_t *value)
{
    uint8_t b = 0U;
    int rc;
    int parse_rc;
    int parse_error = 0;

    if (g_parser_initialized == 0)
    {
        uart_stream_parser_init(&g_parser);
        g_parser_initialized = 1;
    }

    rc = uart_read_byte(uart, &b);
    if (rc <= 0)
    {
        return rc;
    }

    parse_rc = uart_stream_parser_feed(&g_parser, b, id, value, &parse_error);
    if (parse_rc == -1)
    {
        g_last_parse_error = parse_error;
        uart_debug_record_rx_error(&g_parser, b, parse_rc, parse_error);
    }
    else if (parse_rc == 1)
    {
        uart_debug_record_rx_success(*id, *value);
    }
    return parse_rc;
}

int uart_get_last_parse_error(void)
{
    return g_last_parse_error;
}

void uart_get_debug_snapshot(uart_debug_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }

    (void)pthread_mutex_lock(&g_debug_lock);
    *out = g_debug_snapshot;
    (void)pthread_mutex_unlock(&g_debug_lock);
}

int uart_log_init(uint8_t enabled, const char *path)
{
    FILE *fp = NULL;

    (void)pthread_mutex_lock(&g_log_lock);
    if (g_uart_log_fp != NULL) {
        (void)fclose(g_uart_log_fp);
        g_uart_log_fp = NULL;
    }

    if (enabled != 0U) {
        if ((path == NULL) || (path[0] == '\0')) {
            (void)pthread_mutex_unlock(&g_log_lock);
            return -1;
        }

        fp = fopen(path, "a");
        if (fp == NULL) {
            (void)pthread_mutex_unlock(&g_log_lock);
            return -2;
        }

        g_uart_log_fp = fp;
        (void)fprintf(g_uart_log_fp, "===== UART logging started =====\n");
        (void)fflush(g_uart_log_fp);
    }

    (void)pthread_mutex_unlock(&g_log_lock);
    return 0;
}

void uart_log_shutdown(void)
{
    (void)pthread_mutex_lock(&g_log_lock);
    if (g_uart_log_fp != NULL) {
        (void)fprintf(g_uart_log_fp, "===== UART logging stopped =====\n");
        (void)fclose(g_uart_log_fp);
        g_uart_log_fp = NULL;
    }
    (void)pthread_mutex_unlock(&g_log_lock);
}
