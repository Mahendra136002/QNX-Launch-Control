/*
 * config.c - Tiny "key = value" config reader.
 *
 *   # comment
 *   prop.load_tol_pct = 0.5
 *
 * Unknown keys fall back to the default you pass in, so a program
 * still runs (with built-in limits) if the file is missing.
 */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lc_common.h"

#define LC_CFG_MAX  256
#define LC_CFG_LEN  64

struct lc_cfg {
    int  n;
    char key[LC_CFG_MAX][LC_CFG_LEN];
    char val[LC_CFG_MAX][LC_CFG_LEN];
};

static char *trim(char *s)
{
    while (isspace((unsigned char)*s))
        s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1]))
        *--e = '\0';
    return s;
}

lc_cfg_t *lc_cfg_load(const char *path)
{
    FILE *f = fopen(path, "r");
    if (f == NULL)
        return NULL;

    lc_cfg_t *c = calloc(1, sizeof *c);
    if (c == NULL) {
        fclose(f);
        return NULL;
    }

    char line[256];
    int lineno = 0;
    while (fgets(line, sizeof line, f) != NULL) {
        lineno++;
        char *hash = strchr(line, '#');
        if (hash != NULL)
            *hash = '\0';
        char *eq = strchr(line, '=');
        if (eq == NULL)
            continue;
        *eq = '\0';
        char *k = trim(line), *v = trim(eq + 1);
        if (*k == '\0')
            continue;
        if (c->n >= LC_CFG_MAX) {
            fprintf(stderr, "%s:%d: too many entries, ignoring rest\n", path, lineno);
            break;
        }
        snprintf(c->key[c->n], LC_CFG_LEN, "%s", k);
        snprintf(c->val[c->n], LC_CFG_LEN, "%s", v);
        c->n++;
    }
    fclose(f);
    return c;
}

static const char *find(const lc_cfg_t *c, const char *key)
{
    if (c == NULL)
        return NULL;
    for (int i = 0; i < c->n; i++)
        if (strcmp(c->key[i], key) == 0)
            return c->val[i];
    return NULL;
}

float lc_cfg_float(const lc_cfg_t *c, const char *key, float def)
{
    const char *v = find(c, key);
    return v ? strtof(v, NULL) : def;
}

int lc_cfg_int(const lc_cfg_t *c, const char *key, int def)
{
    const char *v = find(c, key);
    return v ? (int)strtol(v, NULL, 0) : def;
}

const char *lc_cfg_str(const lc_cfg_t *c, const char *key, const char *def)
{
    const char *v = find(c, key);
    return v ? v : def;
}

void lc_cfg_free(lc_cfg_t *c)
{
    free(c);
}
