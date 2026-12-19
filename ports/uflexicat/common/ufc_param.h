/*
 * Runtime parameters: one table of named, typed, range-checked settings.
 *
 * This is the single config/setter layer. The USB shell ("get", "set",
 * "params") uses it today; the I2C config channel from grblHAL will call
 * ufc_param_set_value() / ufc_param_get_value() with the same names (or
 * indices), so both paths share the same range checks and state guards.
 *
 * Adding a parameter: put an entry in a module's table and register it.
 *
 *   static int32_t my_value = 5;
 *   static const ufc_param_t my_params[] = {
 *       UFC_PARAM_I32("my.value", &my_value, 0, 10, UFC_PARAM_ANYTIME, NULL,
 *                     "what it does"),
 *   };
 *   UFC_PARAM_REGISTER(my_params);
 *
 * Guards are checked against the EtherCAT state from ufc_ec_state():
 *   UFC_PARAM_ANYTIME     any time (taken at the next cycle, if cyclic)
 *   UFC_PARAM_NOT_OP      refused while slaves are in OP
 *   UFC_PARAM_IDLE_ONLY   refused while process data is cycling; used at
 *                         the next "start"
 * The optional apply() hook runs after the value is stored (on core 0) and
 * may reject it, in which case the old value is restored.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { UFC_PT_I32, UFC_PT_U32, UFC_PT_FLOAT, UFC_PT_BOOL } ufc_param_type_t;
typedef enum { UFC_PARAM_ANYTIME, UFC_PARAM_NOT_OP, UFC_PARAM_IDLE_ONLY } ufc_param_guard_t;

typedef enum {
    UFC_PARAM_OK = 0,
    UFC_PARAM_E_UNKNOWN,
    UFC_PARAM_E_PARSE,
    UFC_PARAM_E_RANGE,
    UFC_PARAM_E_STATE,     // guard refused it in the current EtherCAT state
    UFC_PARAM_E_APPLY,     // apply() hook refused it
} ufc_param_err_t;

typedef struct ufc_param ufc_param_t;
struct ufc_param {
    const char *name;
    ufc_param_type_t type;
    void *ptr;
    float min, max;
    ufc_param_guard_t guard;
    bool (*apply)(const ufc_param_t *p);   // NULL = store only
    const char *help;
};

#define UFC_PARAM_I32(n, p, lo, hi, g, a, h)   { n, UFC_PT_I32,   (void *)(p), (float)(lo), (float)(hi), g, a, h }
#define UFC_PARAM_U32(n, p, lo, hi, g, a, h)   { n, UFC_PT_U32,   (void *)(p), (float)(lo), (float)(hi), g, a, h }
#define UFC_PARAM_FLOAT(n, p, lo, hi, g, a, h) { n, UFC_PT_FLOAT, (void *)(p), (float)(lo), (float)(hi), g, a, h }
#define UFC_PARAM_BOOL(n, p, g, a, h)          { n, UFC_PT_BOOL,  (void *)(p), 0.0f, 1.0f, g, a, h }

void ufc_param_register(const ufc_param_t *params, size_t n);
#define UFC_PARAM_REGISTER(tbl) ufc_param_register((tbl), sizeof(tbl) / sizeof((tbl)[0]))

const ufc_param_t *ufc_param_find(const char *name);
size_t ufc_param_count(void);
const ufc_param_t *ufc_param_at(size_t index);   // stable order, for index-based access

// Set from a string (shell) or a number (binary config channel).
ufc_param_err_t ufc_param_set_str(const char *name, const char *value);
ufc_param_err_t ufc_param_set_value(const ufc_param_t *p, double value);
double ufc_param_get_value(const ufc_param_t *p);
const char *ufc_param_strerror(ufc_param_err_t e);

// Registers the "get", "set" and "params" shell commands.
void ufc_param_shell_init(void);
