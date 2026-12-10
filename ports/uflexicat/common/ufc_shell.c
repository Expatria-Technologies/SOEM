#include "ufc_shell.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"

typedef struct {
    const ufc_shell_cmd_t *cmds;
    size_t n;
    const char *group;
} table_t;

static table_t tables[UFC_SHELL_MAX_TABLES];
static size_t n_tables;
static const char *prompt = "> ";
static char line[UFC_SHELL_LINE_MAX];
static size_t line_len;
static char last_line[UFC_SHELL_LINE_MAX];

static const ufc_shell_cmd_t *find(const char *name)
{
    for (size_t t = 0; t < n_tables; t++) {
        for (size_t i = 0; i < tables[t].n; i++) {
            if (strcmp(tables[t].cmds[i].name, name) == 0) return &tables[t].cmds[i];
        }
    }
    return NULL;
}

void ufc_shell_register(const ufc_shell_cmd_t *cmds, size_t n, const char *group)
{
    if (n_tables >= UFC_SHELL_MAX_TABLES) {
        printf("shell: too many command tables, raise UFC_SHELL_MAX_TABLES\n");
        return;
    }
    for (size_t i = 0; i < n; i++) {
        if (find(cmds[i].name)) printf("shell: duplicate command '%s'\n", cmds[i].name);
    }
    tables[n_tables++] = (table_t){cmds, n, group};
}

static int cmd_help(int argc, char **argv)
{
    if (argc > 1) {
        const ufc_shell_cmd_t *c = find(argv[1]);
        if (!c) { printf("no such command: %s\n", argv[1]); return UFC_SHELL_EFAIL; }
        printf("%s %s\n  %s\n", c->name, c->usage, c->help);
        return 0;
    }
    for (size_t t = 0; t < n_tables; t++) {
        if (tables[t].group) printf("[%s]\n", tables[t].group);
        for (size_t i = 0; i < tables[t].n; i++) {
            const ufc_shell_cmd_t *c = &tables[t].cmds[i];
            char head[48];
            snprintf(head, sizeof(head), "%s %s", c->name, c->usage);
            printf("  %-30s %s\n", head, c->help);
        }
    }
    printf("Up-arrow or '!' repeats the last command.\n");
    return 0;
}

static const ufc_shell_cmd_t shell_cmds[] = {
    { "help", "[cmd]", "list commands, or show one", cmd_help },
};

void ufc_shell_init(const char *p)
{
    if (p) prompt = p;
    UFC_SHELL_REGISTER_GROUP(shell_cmds, "shell");
}

int ufc_shell_exec(char *s)
{
    char *argv[UFC_SHELL_MAX_ARGS];
    int argc = 0;
    char *save = NULL;
    for (char *tok = strtok_r(s, " \t", &save); tok && argc < UFC_SHELL_MAX_ARGS;
         tok = strtok_r(NULL, " \t", &save)) {
        argv[argc++] = tok;
    }
    if (argc == 0) return 0;

    const ufc_shell_cmd_t *c = find(argv[0]);
    if (!c) {
        printf("unknown command '%s' (try help)\n", argv[0]);
        return UFC_SHELL_EFAIL;
    }
    int rc = c->fn(argc, argv);
    if (rc == UFC_SHELL_EUSAGE) printf("usage: %s %s\n", c->name, c->usage);
    return rc;
}

static void run_line(void)
{
    line[line_len] = '\0';
    if (strcmp(line, "!") == 0) {
        strcpy(line, last_line);
        printf("%s\n", line);
    } else if (line_len) {
        strcpy(last_line, line);
    }
    ufc_shell_exec(line);
    line_len = 0;
    printf("%s", prompt);
}

void ufc_shell_poll(void)
{
    static int esc;   // 0 none, 1 got ESC, 2 got ESC [
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (esc == 1) { esc = (ch == '[') ? 2 : 0; continue; }
        if (esc == 2) {
            esc = 0;
            if (ch == 'A') {   // up arrow: recall last line
                while (line_len) { printf("\b \b"); line_len--; }
                line_len = strlen(last_line);
                memcpy(line, last_line, line_len);
                printf("%.*s", (int)line_len, line);
            }
            continue;
        }
        if (ch == 0x1B) { esc = 1; continue; }
        if (ch == '\r' || ch == '\n') {
            if (ch == '\n' && line_len == 0) continue;   // CRLF second half
            printf("\n");
            run_line();
        } else if (ch == 0x08 || ch == 0x7F) {
            if (line_len) { line_len--; printf("\b \b"); }
        } else if (ch == 0x03) {   // ctrl-C: drop the line
            line_len = 0;
            printf("^C\n%s", prompt);
        } else if (ch >= 0x20 && ch < 0x7F && line_len < UFC_SHELL_LINE_MAX - 1) {
            line[line_len++] = (char)ch;
            putchar(ch);
        }
    }
}

bool ufc_parse_i32(const char *s, int32_t *out)
{
    char *end;
    long v = strtol(s, &end, 0);
    if (end == s || *end) return false;
    *out = (int32_t)v;
    return true;
}

bool ufc_parse_u32(const char *s, uint32_t *out)
{
    char *end;
    if (*s == '-') return false;
    unsigned long v = strtoul(s, &end, 0);
    if (end == s || *end) return false;
    *out = (uint32_t)v;
    return true;
}

bool ufc_parse_float(const char *s, float *out)
{
    // Hand-rolled instead of strtof: newlib's strtod allocates from the heap
    // (Balloc), and this keeps the firmware malloc-free. Accepts
    // [+-]digits[.digits][e[+-]digits]; good to float precision for params.
    const char *p = s;
    bool neg = false, any = false;
    if (*p == '+' || *p == '-') neg = (*p++ == '-');
    double v = 0.0;
    while (*p >= '0' && *p <= '9') { v = v * 10.0 + (*p++ - '0'); any = true; }
    if (*p == '.') {
        p++;
        double scale = 0.1;
        while (*p >= '0' && *p <= '9') { v += (*p++ - '0') * scale; scale *= 0.1; any = true; }
    }
    if (!any) return false;
    if (*p == 'e' || *p == 'E') {
        p++;
        bool eneg = false;
        int e = 0, ed = 0;
        if (*p == '+' || *p == '-') eneg = (*p++ == '-');
        while (*p >= '0' && *p <= '9' && e < 400) { e = e * 10 + (*p++ - '0'); ed++; }
        if (!ed) return false;
        while (e--) v = eneg ? v / 10.0 : v * 10.0;
    }
    if (*p) return false;
    *out = (float)(neg ? -v : v);
    return true;
}
