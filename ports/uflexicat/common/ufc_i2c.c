#include "ufc_i2c.h"

#include <stdio.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "pico/i2c_slave.h"
#include "pico/stdio/driver.h"
#include "pico/stdlib.h"

#include "ufc_board.h"
#include "ufc_ec.h"
#include "ufc_param.h"
#include "ufc_shell.h"

#define I2C_PORT i2c1

// ------------------------------------------------------------- helpers --

uint8_t ufc_i2c_crc8(const uint8_t *p, size_t n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) c = (uint8_t)((c & 0x80) ? (c << 1) ^ 0x07 : c << 1);
    }
    return c;
}

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }

// Response under construction
typedef struct {
    uint8_t status;
    uint8_t len;
    uint8_t *pl;   // payload area (resp + 3)
} out_t;

static void out_text(out_t *o, uint8_t status, const char *msg)
{
    size_t n = strlen(msg);
    if (n > UFC_I2C_MAX_PAYLOAD) n = UFC_I2C_MAX_PAYLOAD;
    memcpy(o->pl, msg, n);
    o->len = (uint8_t)n;
    o->status = status;
}

static void out_append_text(out_t *o, const char *msg)
{
    size_t n = strlen(msg);
    if (n > (size_t)(UFC_I2C_MAX_PAYLOAD - o->len)) n = UFC_I2C_MAX_PAYLOAD - o->len;
    memcpy(o->pl + o->len, msg, n);
    o->len = (uint8_t)(o->len + n);
}

// --------------------------------------------------- shell output capture --

#define CAPTURE_SIZE 2048
static char cap_buf[CAPTURE_SIZE];
static uint16_t cap_len;
static bool cap_trunc;

static void cap_out_chars(const char *buf, int len)
{
    for (int i = 0; i < len; i++) {
        if (buf[i] == '\r') continue;
        if (cap_len < CAPTURE_SIZE) cap_buf[cap_len++] = buf[i];
        else cap_trunc = true;
    }
}

static int cap_in_chars(char *buf, int len)
{
    (void)buf; (void)len;
    return PICO_ERROR_NO_DATA;
}

static stdio_driver_t cap_driver = {
    .out_chars = cap_out_chars,
    .in_chars = cap_in_chars,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = false,
#endif
};

// --------------------------------------------------------- EC_IRQ line --
// Active low, open-drain style (driven low or released; pull-ups both sides).
// Asserted while a reply is waiting to be read or attention causes are set.

static volatile bool reply_pending;
static volatile uint8_t attn;          // UFC_I2C_ATTN_* causes, cleared by STATUS
static volatile uint8_t reply_seq;     // seq of the last published reply
static ufc_ec_state_t attn_last_state;
static uint32_t attn_last_errs;
static volatile bool phy_present;

static uint32_t err_total(void)
{
    ufc_cycle_stats_t *st = ufc_ec_stats();
    return st->no_frame + st->overruns + st->wkc_low;
}

static void irq_pin_update(void)
{
    bool on = reply_pending || attn;
    gpio_set_dir(UFC_PIN_EC_IRQ, on);   // out (low) = asserted, in = released
}

uint8_t ufc_i2c_flags(void)
{
    return (uint8_t)((reply_pending ? UFC_I2C_FLAG_REPLY : 0) | (attn ? UFC_I2C_FLAG_ATTN : 0));
}

uint8_t ufc_i2c_reply_seq(void) { return reply_seq; }

static void attn_set(uint8_t cause)
{
    uint32_t irq = save_and_disable_interrupts();
    attn |= cause;
    irq_pin_update();
    restore_interrupts(irq);
}

static void attn_check(void)
{
    ufc_ec_state_t s = ufc_ec_state();
    uint8_t c = 0;
    if (s != attn_last_state) {
        c |= UFC_I2C_ATTN_STATE;
        if (s == UFC_EC_FAULT) c |= UFC_I2C_ATTN_FAULT;
        attn_last_state = s;
    }
    uint32_t e = err_total();
    if (e != attn_last_errs) {
        if (ufc_ec_is_cycling() && e > attn_last_errs) c |= UFC_I2C_ATTN_ERRORS;
        attn_last_errs = e;
    }
    if (c) attn_set(c);
}

void ufc_i2c_set_phy_present(bool present)
{
    if (present != phy_present) {
        phy_present = present;
        attn_set(UFC_I2C_ATTN_PHY);
    }
}

// ------------------------------------------------------------ commands --

static void cmd_ping(out_t *o)
{
    o->pl[0] = UFC_I2C_PROTO;
    o->pl[1] = UFC_I2C_MAX_PAYLOAD;
    wr16(o->pl + 2, (uint16_t)ufc_param_count());
    o->pl[4] = (uint8_t)ufc_ec_state();
    o->len = 5;
}

static void cmd_status(out_t *o)
{
    ufc_cycle_stats_t *st = ufc_ec_stats();
    ecx_contextt *ctx = ufc_ec_ctx();
    const ufc_param_t *pc = ufc_param_find("ec.cycle_ns");
    uint8_t *p = o->pl;
    memset(p, 0, 40);
    p[0] = (uint8_t)ufc_ec_state();
    p[1] = (uint8_t)((ufc_ec_is_cycling() ? 1 : 0) | (phy_present ? 2 : 0) | (ufc_ec_dc_locked() ? 4 : 0));
    p[2] = (uint8_t)ctx->slavecount;
    uint32_t irq = save_and_disable_interrupts();
    p[3] = attn;                       // causes since the last STATUS, then cleared
    attn = 0;
    irq_pin_update();
    restore_interrupts(irq);
    attn_last_errs = err_total();
    wr32(p + 4, (uint32_t)st->cycles);
    wr16(p + 8, (uint16_t)(int16_t)st->last_wkc);
    wr16(p + 10, (uint16_t)(int16_t)st->expected_wkc);
    wr32(p + 12, st->wkc_low);
    wr32(p + 16, st->no_frame);
    wr32(p + 20, st->overruns);
    wr32(p + 24, st->rtt_max_ns);
    wr32(p + 28, st->late_max_ns);
    wr32(p + 32, (uint32_t)st->dc_err_ns);
    wr32(p + 36, pc ? (uint32_t)ufc_param_get_value(pc) : 0);
    o->len = 40;
}

static const ufc_param_t *param_arg(const uint8_t *pl, uint8_t len, out_t *o)
{
    if (len < 2) { out_text(o, UFC_I2C_E_LEN, "need index u16"); return NULL; }
    const ufc_param_t *p = ufc_param_at(rd16(pl));
    if (!p) out_text(o, UFC_I2C_E_ARG, "no such parameter index");
    return p;
}

static void put_value(uint8_t *dst, const ufc_param_t *p)
{
    double v = ufc_param_get_value(p);
    switch (p->type) {
    case UFC_PT_I32: wr32(dst, (uint32_t)(int32_t)v); break;
    case UFC_PT_FLOAT: { float f = (float)v; uint32_t u; memcpy(&u, &f, 4); wr32(dst, u); break; }
    default: wr32(dst, (uint32_t)v); break;
    }
}

static void cmd_param_info(const uint8_t *pl, uint8_t len, out_t *o)
{
    const ufc_param_t *p = param_arg(pl, len, o);
    if (!p) return;
    o->pl[0] = (uint8_t)p->type;
    o->pl[1] = (uint8_t)p->guard;
    uint32_t u;
    memcpy(&u, &p->min, 4); wr32(o->pl + 2, u);
    memcpy(&u, &p->max, 4); wr32(o->pl + 6, u);
    o->len = 10;
    out_append_text(o, p->name);
}

static void cmd_param_get(const uint8_t *pl, uint8_t len, out_t *o)
{
    const ufc_param_t *p = param_arg(pl, len, o);
    if (!p) return;
    o->pl[0] = (uint8_t)p->type;
    put_value(o->pl + 1, p);
    o->len = 5;
}

static void cmd_param_set(const uint8_t *pl, uint8_t len, out_t *o)
{
    const ufc_param_t *p = param_arg(pl, len, o);
    if (!p) return;
    if (len < 6) { out_text(o, UFC_I2C_E_LEN, "need index u16 + value[4]"); return; }
    uint32_t u = rd32(pl + 2);
    double v;
    switch (p->type) {
    case UFC_PT_I32: v = (int32_t)u; break;
    case UFC_PT_FLOAT: { float f; memcpy(&f, &u, 4); v = f; break; }
    default: v = u; break;
    }
    ufc_param_err_t e = ufc_param_set_value(p, v);
    switch (e) {
    case UFC_PARAM_OK: o->status = UFC_I2C_OK; o->len = 0; break;
    case UFC_PARAM_E_STATE: out_text(o, UFC_I2C_E_STATE, ufc_param_strerror(e)); break;
    case UFC_PARAM_E_APPLY: out_text(o, UFC_I2C_E_FAIL, ufc_param_strerror(e)); break;
    default: out_text(o, UFC_I2C_E_ARG, ufc_param_strerror(e)); break;
    }
}

static void cmd_param_find(const uint8_t *pl, uint8_t len, out_t *o)
{
    char name[UFC_I2C_MAX_PAYLOAD + 1];
    memcpy(name, pl, len);
    name[len] = '\0';
    for (size_t i = 0; i < ufc_param_count(); i++) {
        if (!strcmp(ufc_param_at(i)->name, name)) {
            wr16(o->pl, (uint16_t)i);
            o->len = 2;
            return;
        }
    }
    out_text(o, UFC_I2C_E_ARG, "unknown parameter");
}

static void ec_result(out_t *o, bool ok, const ufc_ec_req_t *r)
{
    o->status = ok && r->result >= 0 ? UFC_I2C_OK : UFC_I2C_E_FAIL;
    wr32(o->pl, (uint32_t)r->result);
    o->len = 4;
    out_append_text(o, r->msg);
}

static void cmd_ec(const uint8_t *pl, uint8_t len, out_t *o)
{
    if (len < 1) { out_text(o, UFC_I2C_E_LEN, "need op u8"); return; }
    ufc_ec_req_t r = {0};
    uint32_t tmo = 2000;
    switch (pl[0]) {
    case 1: r.type = UFC_REQ_SCAN; tmo = 10000; break;
    case 2: r.type = UFC_REQ_START; tmo = 15000; break;
    case 3: r.type = UFC_REQ_START; r.a[0] = 1; tmo = 15000; break;
    case 4: r.type = UFC_REQ_STOP; break;
    case 5: r.type = UFC_REQ_STATE; r.a[0] = EC_STATE_SAFE_OP; tmo = 5000; break;
    case 6: r.type = UFC_REQ_STATE; r.a[0] = EC_STATE_OPERATIONAL; tmo = 5000; break;
    default: out_text(o, UFC_I2C_E_ARG, "op 1..6"); return;
    }
    bool ok = ufc_ec_request(&r, tmo);
    ec_result(o, ok, &r);
}

static void cmd_sdo(const uint8_t *pl, uint8_t len, out_t *o, bool write)
{
    if (len < 6) { out_text(o, UFC_I2C_E_LEN, "need slave u16, index u16, sub u8, size/data"); return; }
    ufc_ec_req_t r = {0};
    r.type = write ? UFC_REQ_SDO_WRITE : UFC_REQ_SDO_READ;
    r.a[0] = rd16(pl);
    r.a[1] = rd16(pl + 2);
    r.a[2] = pl[4];
    if (write) {
        int n = len - 5;
        if (n < 1 || n > (int)sizeof(r.data)) { out_text(o, UFC_I2C_E_ARG, "data 1..32 bytes"); return; }
        memcpy(r.data, pl + 5, (size_t)n);
        r.a[3] = n;
    } else {
        r.a[3] = pl[5];
        if (r.a[3] < 1 || r.a[3] > (int)sizeof(r.data)) { out_text(o, UFC_I2C_E_ARG, "size 1..32"); return; }
    }
    if (ufc_ec_state() == UFC_EC_OP || ufc_ec_state() == UFC_EC_OP_REQUESTED) {
        out_text(o, UFC_I2C_E_STATE, "SDO refused in OP");
        return;
    }
    bool ok = ufc_ec_request(&r, 2000);
    if (!ok || r.result < 0) { out_text(o, UFC_I2C_E_FAIL, r.msg[0] ? r.msg : "timeout"); return; }
    o->status = UFC_I2C_OK;
    if (write) { o->len = 0; return; }
    int n = r.result > (int)sizeof(r.data) ? (int)sizeof(r.data) : r.result;
    memcpy(o->pl, r.data, (size_t)n);
    o->len = (uint8_t)n;
}

static void cmd_shell_exec(const uint8_t *pl, uint8_t len, out_t *o)
{
    char line[UFC_I2C_MAX_PAYLOAD + 1];
    memcpy(line, pl, len);
    line[len] = '\0';
    cap_len = 0;
    cap_trunc = false;
    stdio_flush();
    stdio_set_driver_enabled(&cap_driver, true);
    int rc = ufc_shell_exec(line);
    stdio_flush();
    stdio_set_driver_enabled(&cap_driver, false);
    o->pl[0] = (uint8_t)(int8_t)rc;
    wr16(o->pl + 1, cap_len);
    o->pl[3] = cap_trunc;
    o->len = 4;
}

static void cmd_shell_read(const uint8_t *pl, uint8_t len, out_t *o)
{
    if (len < 2) { out_text(o, UFC_I2C_E_LEN, "need offset u16"); return; }
    uint16_t off = rd16(pl);
    if (off > cap_len) off = cap_len;
    uint16_t n = (uint16_t)(cap_len - off);
    if (n > UFC_I2C_MAX_PAYLOAD) n = UFC_I2C_MAX_PAYLOAD;
    memcpy(o->pl, cap_buf + off, n);
    o->len = (uint8_t)n;
}

size_t ufc_i2c_process(const uint8_t *req, size_t req_len, uint8_t *resp)
{
    out_t o = { .status = UFC_I2C_OK, .len = 0, .pl = resp + 3 };
    uint8_t seq = req_len > 1 ? req[1] : 0;

    if (req_len < 4 || req[2] > UFC_I2C_MAX_PAYLOAD || req_len < (size_t)req[2] + 4u) {
        out_text(&o, UFC_I2C_E_LEN, "short frame or len too large");
    } else if (ufc_i2c_crc8(req, (size_t)req[2] + 3u) != req[req[2] + 3]) {
        out_text(&o, UFC_I2C_E_CRC, "bad crc");
    } else {
        const uint8_t *pl = req + 3;
        uint8_t len = req[2];
        switch (req[0]) {
        case UFC_I2C_CMD_PING:       cmd_ping(&o); break;
        case UFC_I2C_CMD_STATUS:     cmd_status(&o); break;
        case UFC_I2C_CMD_PARAM_INFO: cmd_param_info(pl, len, &o); break;
        case UFC_I2C_CMD_PARAM_GET:  cmd_param_get(pl, len, &o); break;
        case UFC_I2C_CMD_PARAM_SET:  cmd_param_set(pl, len, &o); break;
        case UFC_I2C_CMD_PARAM_FIND: cmd_param_find(pl, len, &o); break;
        case UFC_I2C_CMD_EC:         cmd_ec(pl, len, &o); break;
        case UFC_I2C_CMD_SDO_READ:   cmd_sdo(pl, len, &o, false); break;
        case UFC_I2C_CMD_SDO_WRITE:  cmd_sdo(pl, len, &o, true); break;
        case UFC_I2C_CMD_SHELL_EXEC: cmd_shell_exec(pl, len, &o); break;
        case UFC_I2C_CMD_SHELL_READ: cmd_shell_read(pl, len, &o); break;
        default: out_text(&o, UFC_I2C_E_CMD, "unknown command"); break;
        }
    }
    resp[0] = o.status;
    resp[1] = seq;
    resp[2] = o.len;
    resp[3 + o.len] = ufc_i2c_crc8(resp, 3u + o.len);
    return 4u + o.len;
}

// ---------------------------------------------------------------- wire --
// IRQ side: collect a write into rx_buf; on STOP hand it to the main loop.
// Reads always stream the current response from byte 0.

static uint8_t rx_buf[UFC_I2C_FRAME_MAX];
static volatile uint8_t rx_len;
static bool rx_overflow;

static uint8_t req_buf[UFC_I2C_FRAME_MAX];
static volatile uint8_t req_len;
static volatile bool req_pending;    // main loop has work
static volatile bool busy;           // from accept until response published
static volatile uint8_t overrun_seq;
static volatile bool overrun;

static uint8_t resp_a[UFC_I2C_FRAME_MAX], resp_b[UFC_I2C_FRAME_MAX];
static uint8_t *volatile resp_cur = resp_a;   // what reads return
static volatile uint8_t resp_cur_len;
static uint8_t tx_idx;
static volatile bool resp_final;   // resp_cur is a real reply, not BUSY/IDLE

static void make_simple(uint8_t *f, uint8_t status, uint8_t seq)
{
    f[0] = status;
    f[1] = seq;
    f[2] = 0;
    f[3] = ufc_i2c_crc8(f, 3);
}

static void __not_in_flash_func(i2c_handler)(i2c_inst_t *i2c, i2c_slave_event_t ev)
{
    switch (ev) {
    case I2C_SLAVE_RECEIVE: {
        uint8_t b = i2c_read_byte_raw(i2c);
        if (rx_len < sizeof(rx_buf)) rx_buf[rx_len++] = b;
        else rx_overflow = true;
        break;
    }
    case I2C_SLAVE_REQUEST:
        i2c_write_byte_raw(i2c, tx_idx < resp_cur_len ? resp_cur[tx_idx] : 0xFF);
        tx_idx++;
        break;
    case I2C_SLAVE_FINISH:
        if (rx_len) {
            if (busy) {
                overrun = true;
                overrun_seq = rx_len > 1 ? rx_buf[1] : 0;
            } else {
                memcpy(req_buf, rx_buf, rx_len);
                req_len = rx_overflow ? 0 : rx_len;   // 0 -> E_LEN
                // publish BUSY for this seq straight away
                uint8_t *f = (resp_cur == resp_a) ? resp_b : resp_a;
                make_simple(f, UFC_I2C_BUSY, rx_len > 1 ? rx_buf[1] : 0);
                resp_cur = f;
                resp_cur_len = 4;
                resp_final = false;
                if (reply_pending) { reply_pending = false; irq_pin_update(); }
                busy = true;
                req_pending = true;
            }
        }
        if (tx_idx >= 3 && resp_final && reply_pending) {
            reply_pending = false;          // controller has read the reply header
            irq_pin_update();
        }
        rx_len = 0;
        rx_overflow = false;
        tx_idx = 0;
        break;
    }
}

void ufc_i2c_poll(void)
{
    attn_check();
    if (!req_pending) return;
    uint8_t *f = (resp_cur == resp_a) ? resp_b : resp_a;   // the one reads aren't using
    size_t n = ufc_i2c_process(req_buf, req_len, f);
    if (overrun) {
        overrun = false;
        make_simple(f, UFC_I2C_E_OVERRUN, overrun_seq);
        n = 4;
    }
    uint32_t irq = save_and_disable_interrupts();
    resp_cur = f;
    resp_cur_len = (uint8_t)n;
    resp_final = true;
    reply_seq = f[1];
    reply_pending = true;
    req_pending = false;
    busy = false;
    irq_pin_update();
    restore_interrupts(irq);
}

// ----------------------------------------------------- shell test hook --

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void dump_frame(const uint8_t *f, size_t n)
{
    printf("status 0x%02x seq %u len %u crc %s\n", f[0], f[1], f[2],
           ufc_i2c_crc8(f, 3u + f[2]) == f[3 + f[2]] ? "ok" : "BAD");
    printf("  hex:");
    for (size_t i = 0; i < n; i++) printf(" %02x", f[i]);
    printf("\n  txt: \"");
    for (uint8_t i = 0; i < f[2]; i++) {
        char c = (char)f[3 + i];
        putchar(c >= 32 && c < 127 ? c : '.');
    }
    printf("\"\n");
}

// i2c <cmd> [byte|"text" ...]: build a request, run it like the wire does.
static int cmd_i2c(int argc, char **argv)
{
    if (argc < 2) return UFC_SHELL_EUSAGE;
    static uint8_t seq;
    uint8_t req[UFC_I2C_FRAME_MAX + 8];
    uint32_t v;
    if (!ufc_parse_u32(argv[1], &v) || v > 255) return UFC_SHELL_EUSAGE;
    req[0] = (uint8_t)v;
    req[1] = ++seq;
    size_t n = 0;
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (a[0] == '"') {
            // text; the shell split on spaces, so glue words back until the closing quote
            a++;
            for (;;) {
                size_t l = strlen(a);
                bool end = l && a[l - 1] == '"';
                if (end) l--;
                if (n + l > UFC_I2C_MAX_PAYLOAD) { printf("payload too long\n"); return UFC_SHELL_EFAIL; }
                memcpy(req + 3 + n, a, l);
                n += l;
                if (end || i + 1 >= argc) break;
                if (n + 1 > UFC_I2C_MAX_PAYLOAD) { printf("payload too long\n"); return UFC_SHELL_EFAIL; }
                req[3 + n++] = ' ';
                a = argv[++i];
            }
        } else {
            if (!ufc_parse_u32(a, &v) || v > 255) {
                // allow a run of hex digits like 0a0b0c
                size_t l = strlen(a);
                if (l % 2) return UFC_SHELL_EUSAGE;
                for (size_t k = 0; k < l; k += 2) {
                    int hi = hexval(a[k]), lo = hexval(a[k + 1]);
                    if (hi < 0 || lo < 0 || n >= UFC_I2C_MAX_PAYLOAD) return UFC_SHELL_EUSAGE;
                    req[3 + n++] = (uint8_t)(hi << 4 | lo);
                }
                continue;
            }
            if (n >= UFC_I2C_MAX_PAYLOAD) { printf("payload too long\n"); return UFC_SHELL_EFAIL; }
            req[3 + n++] = (uint8_t)v;
        }
    }
    req[2] = (uint8_t)n;
    req[3 + n] = ufc_i2c_crc8(req, 3 + n);
    printf("req:");
    for (size_t i = 0; i < n + 4; i++) printf(" %02x", req[i]);
    printf("\n");
    static uint8_t resp[UFC_I2C_FRAME_MAX];
    size_t rn = ufc_i2c_process(req, n + 4, resp);
    dump_frame(resp, rn);
    printf("EC_IRQ %s (flags 0x%02x)\n", gpio_is_dir_out(UFC_PIN_EC_IRQ) ? "asserted" : "released",
           ufc_i2c_flags());
    return 0;
}

static const ufc_shell_cmd_t i2c_cmds[] = {
    { "i2c", "<cmd> [byte|hexrun|\"text\" ...]", "run one I2C protocol request locally (docs/i2c_protocol.md)", cmd_i2c },
};

void ufc_i2c_init(void)
{
    gpio_init(UFC_PIN_EC_IRQ);
    gpio_put(UFC_PIN_EC_IRQ, 0);
    gpio_pull_up(UFC_PIN_EC_IRQ);
    gpio_set_dir(UFC_PIN_EC_IRQ, GPIO_IN);   // released
    attn_last_state = ufc_ec_state();
    attn_last_errs = err_total();

    make_simple(resp_a, UFC_I2C_IDLE, 0);
    resp_cur = resp_a;
    resp_cur_len = 4;

    gpio_init(UFC_PIN_SDA);
    gpio_set_function(UFC_PIN_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(UFC_PIN_SDA);
    gpio_init(UFC_PIN_SCL);
    gpio_set_function(UFC_PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(UFC_PIN_SCL);
    i2c_init(I2C_PORT, 400000);   // target mode ignores the rate except for timing limits
    i2c_slave_init(I2C_PORT, UFC_I2C_ADDR, i2c_handler);

    UFC_SHELL_REGISTER_GROUP(i2c_cmds, "i2c");
}
