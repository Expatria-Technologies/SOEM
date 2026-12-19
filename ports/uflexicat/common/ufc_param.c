#include "ufc_param.h"

#include <stdio.h>
#include <string.h>
#include "ufc_ec.h"
#include "ufc_shell.h"

#define MAX_PARAM_TABLES 16

typedef struct { const ufc_param_t *p; size_t n; } ptable_t;
static ptable_t ptables[MAX_PARAM_TABLES];
static size_t n_ptables;

void ufc_param_register(const ufc_param_t *params, size_t n)
{
    if (n_ptables < MAX_PARAM_TABLES) {
        ptables[n_ptables++] = (ptable_t){params, n};
    } else {
        printf("param: too many tables\n");
    }
}

size_t ufc_param_count(void)
{
    size_t n = 0;
    for (size_t t = 0; t < n_ptables; t++) n += ptables[t].n;
    return n;
}

const ufc_param_t *ufc_param_at(size_t index)
{
    for (size_t t = 0; t < n_ptables; t++) {
        if (index < ptables[t].n) return &ptables[t].p[index];
        index -= ptables[t].n;
    }
    return NULL;
}

const ufc_param_t *ufc_param_find(const char *name)
{
    for (size_t t = 0; t < n_ptables; t++) {
        for (size_t i = 0; i < ptables[t].n; i++) {
            if (strcmp(ptables[t].p[i].name, name) == 0) return &ptables[t].p[i];
        }
    }
    return NULL;
}

double ufc_param_get_value(const ufc_param_t *p)
{
    switch (p->type) {
    case UFC_PT_I32:   return *(volatile int32_t *)p->ptr;
    case UFC_PT_U32:   return *(volatile uint32_t *)p->ptr;
    case UFC_PT_FLOAT: return *(volatile float *)p->ptr;
    case UFC_PT_BOOL:  return *(volatile bool *)p->ptr ? 1.0 : 0.0;
    }
    return 0.0;
}

static void store(const ufc_param_t *p, double v)
{
    switch (p->type) {
    case UFC_PT_I32:   *(volatile int32_t *)p->ptr = (int32_t)v; break;
    case UFC_PT_U32:   *(volatile uint32_t *)p->ptr = (uint32_t)v; break;
    case UFC_PT_FLOAT: *(volatile float *)p->ptr = (float)v; break;
    case UFC_PT_BOOL:  *(volatile bool *)p->ptr = v != 0.0; break;
    }
}

static bool guard_ok(ufc_param_guard_t g)
{
    ufc_ec_state_t s = ufc_ec_state();
    switch (g) {
    case UFC_PARAM_ANYTIME:   return true;
    case UFC_PARAM_NOT_OP:    return s != UFC_EC_OP && s != UFC_EC_OP_REQUESTED;
    case UFC_PARAM_IDLE_ONLY: return !ufc_ec_is_cycling();
    }
    return false;
}

ufc_param_err_t ufc_param_set_value(const ufc_param_t *p, double v)
{
    if (!p) return UFC_PARAM_E_UNKNOWN;
    if (p->type == UFC_PT_I32 || p->type == UFC_PT_U32 || p->type == UFC_PT_BOOL) {
        if (v != (double)(int64_t)v) return UFC_PARAM_E_PARSE;
    }
    if (v < p->min || v > p->max) return UFC_PARAM_E_RANGE;
    if (!guard_ok(p->guard)) return UFC_PARAM_E_STATE;

    double old = ufc_param_get_value(p);
    store(p, v);
    if (p->apply && !p->apply(p)) {
        store(p, old);
        return UFC_PARAM_E_APPLY;
    }
    return UFC_PARAM_OK;
}

ufc_param_err_t ufc_param_set_str(const char *name, const char *value)
{
    const ufc_param_t *p = ufc_param_find(name);
    if (!p) return UFC_PARAM_E_UNKNOWN;
    double v;
    if (p->type == UFC_PT_BOOL && (!strcmp(value, "on") || !strcmp(value, "true"))) {
        v = 1;
    } else if (p->type == UFC_PT_BOOL && (!strcmp(value, "off") || !strcmp(value, "false"))) {
        v = 0;
    } else if (p->type == UFC_PT_FLOAT) {
        float f;
        if (!ufc_parse_float(value, &f)) return UFC_PARAM_E_PARSE;
        v = f;
    } else {
        int32_t i;
        uint32_t u;
        if (ufc_parse_i32(value, &i) && (p->type != UFC_PT_U32 || i >= 0)) v = i;
        else if (ufc_parse_u32(value, &u)) v = u;
        else return UFC_PARAM_E_PARSE;
    }
    return ufc_param_set_value(p, v);
}

const char *ufc_param_strerror(ufc_param_err_t e)
{
    switch (e) {
    case UFC_PARAM_OK:        return "ok";
    case UFC_PARAM_E_UNKNOWN: return "unknown parameter";
    case UFC_PARAM_E_PARSE:   return "bad value";
    case UFC_PARAM_E_RANGE:   return "out of range";
    case UFC_PARAM_E_STATE:   return "not allowed in the current EtherCAT state";
    case UFC_PARAM_E_APPLY:   return "rejected by the hardware layer";
    }
    return "?";
}

static void print_param(const ufc_param_t *p, bool verbose)
{
    static const char *guard[] = {"", " [not in OP]", " [idle only]"};
    double v = ufc_param_get_value(p);
    if (p->type == UFC_PT_FLOAT) printf("%-22s = %g", p->name, v);
    else printf("%-22s = %ld", p->name, (long)v);
    if (verbose) {
        if (p->type == UFC_PT_FLOAT) printf("   (%g..%g)", (double)p->min, (double)p->max);
        else printf("   (%ld..%ld)", (long)p->min, (long)p->max);
        printf("%s  %s", guard[p->guard], p->help);
    }
    printf("\n");
}

static int cmd_params(int argc, char **argv)
{
    const char *filter = argc > 1 ? argv[1] : NULL;
    for (size_t i = 0; i < ufc_param_count(); i++) {
        const ufc_param_t *p = ufc_param_at(i);
        if (!filter || strncmp(p->name, filter, strlen(filter)) == 0) print_param(p, true);
    }
    return 0;
}

static int cmd_get(int argc, char **argv)
{
    if (argc != 2) return UFC_SHELL_EUSAGE;
    const ufc_param_t *p = ufc_param_find(argv[1]);
    if (!p) { printf("unknown parameter %s (try params)\n", argv[1]); return UFC_SHELL_EFAIL; }
    print_param(p, true);
    return 0;
}

static int cmd_set(int argc, char **argv)
{
    if (argc != 3) return UFC_SHELL_EUSAGE;
    ufc_param_err_t e = ufc_param_set_str(argv[1], argv[2]);
    if (e != UFC_PARAM_OK) {
        printf("set %s: %s\n", argv[1], ufc_param_strerror(e));
        return UFC_SHELL_EFAIL;
    }
    print_param(ufc_param_find(argv[1]), false);
    return 0;
}

static const ufc_shell_cmd_t param_cmds[] = {
    { "params", "[prefix]",      "list parameters with ranges and guards", cmd_params },
    { "get",    "<name>",        "show one parameter", cmd_get },
    { "set",    "<name> <value>", "change a parameter (range + state checked)", cmd_set },
};

void ufc_param_shell_init(void)
{
    UFC_SHELL_REGISTER_GROUP(param_cmds, "config");
}
