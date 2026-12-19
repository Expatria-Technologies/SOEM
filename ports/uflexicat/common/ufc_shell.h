/*
 * Minimal USB-CDC command shell for the uFlexiCAT coprocessor.
 *
 * Runs on core 0 only. ufc_shell_poll() never blocks waiting for input, so
 * it can sit in core 0's main loop. Commands that need the EtherCAT port go
 * through the core-1 request channel in ufc_ec.c; the shell itself never
 * touches SOEM or RMII state.
 *
 * Extending: each module defines a static table and registers it once at
 * start-up. Names must be unique across tables.
 *
 *   static int cmd_foo(int argc, char **argv) { ...; return 0; }
 *   static const ufc_shell_cmd_t foo_cmds[] = {
 *       { "foo", "<n>", "does foo n times", cmd_foo },
 *   };
 *   void foo_init(void) { UFC_SHELL_REGISTER(foo_cmds); }
 *
 * A handler returns 0 on success or a negative UFC_SHELL_E* code; the shell
 * prints a generic message for codes the handler did not explain itself.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UFC_SHELL_MAX_ARGS   12
#define UFC_SHELL_LINE_MAX   128
#define UFC_SHELL_MAX_TABLES 16

enum {
    UFC_SHELL_OK = 0,
    UFC_SHELL_EUSAGE = -1,   // wrong arguments: shell prints the usage line
    UFC_SHELL_EFAIL = -2,    // handler already printed why
};

typedef struct {
    const char *name;
    const char *usage;   // argument summary, "" if none
    const char *help;    // one line
    int (*fn)(int argc, char **argv);
} ufc_shell_cmd_t;

void ufc_shell_init(const char *prompt);
void ufc_shell_register(const ufc_shell_cmd_t *cmds, size_t n, const char *group);
#define UFC_SHELL_REGISTER_GROUP(tbl, group) ufc_shell_register((tbl), sizeof(tbl) / sizeof((tbl)[0]), (group))
#define UFC_SHELL_REGISTER(tbl) UFC_SHELL_REGISTER_GROUP(tbl, NULL)

// Call often from core 0's loop. Reads whatever input is pending, runs a
// command when a line is complete.
void ufc_shell_poll(void);

// Run one command line directly (scripts, tests, a future I2C/remote path).
int ufc_shell_exec(char *line);

// Number parsing helpers for handlers: accept decimal, 0x hex, negative.
bool ufc_parse_i32(const char *s, int32_t *out);
bool ufc_parse_u32(const char *s, uint32_t *out);
bool ufc_parse_float(const char *s, float *out);
