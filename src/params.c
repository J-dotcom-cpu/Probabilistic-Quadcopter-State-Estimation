/*
 * params.c - the parameter table, range checks and EEPROM storage (block 0)
 *   word 0      : PARAM_MAGIC (tells "never saved" apart from saved values)
 *   word 1..N   : the parameter values, as raw float bits, in table order
 */
#include <string.h>
#include "params.h"
#include "control.h"     /* DEF_... defaults */
#include "eeprom.h"
#include "watchdog.h"

#define PARAM_MAGIC  0x51464331u     /* "QFC1": change it if the table layout changes */
#define EE_BLOCK     0u

params_t P;

typedef struct {
    const char *name;     /* max 16 characters, shown in QGC */
    float      *value;
    float       def, min, max;
} param_def_t;

static const param_def_t table[] = {
    /* name          variable         default          min    max    */
    { "ANG_KP",      &P.ang_kp,       DEF_ANG_KP,      0.0f,  15.0f  },
    { "ROLL_KP",     &P.roll_kp,      DEF_RATE_KP,     0.0f,  20.0f  },
    { "ROLL_KI",     &P.roll_ki,      DEF_RATE_KI,     0.0f,  50.0f  },
    { "ROLL_KD",     &P.roll_kd,      DEF_RATE_KD,     0.0f,  0.5f   },
    { "PITCH_KP",    &P.pitch_kp,     DEF_RATE_KP,     0.0f,  20.0f  },
    { "PITCH_KI",    &P.pitch_ki,     DEF_RATE_KI,     0.0f,  50.0f  },
    { "PITCH_KD",    &P.pitch_kd,     DEF_RATE_KD,     0.0f,  0.5f   },
    { "YAW_KP",      &P.yaw_kp,       DEF_YAW_KP,      0.0f,  20.0f  },
    { "YAW_KI",      &P.yaw_ki,       DEF_YAW_KI,      0.0f,  50.0f  },
    { "I_MAX",       &P.i_max,        DEF_I_MAX,       0.0f,  0.5f   },
    { "ROLL_TRIM",   &P.roll_trim,    0.0f,          -10.0f,  10.0f  },
    { "PITCH_TRIM",  &P.pitch_trim,   0.0f,          -10.0f,  10.0f  },
    { "PARAM_RESET", &P.reset,        0.0f,            0.0f,  1.0f   },
};
#define N_PARAMS ((int)(sizeof table / sizeof table[0]))

static int loaded = 0;
static int ee_ok  = 0;

static uint32_t f2u(float f)    { uint32_t u; memcpy(&u, &f, 4); return u; }
static float    u2f(uint32_t u) { float f;    memcpy(&f, &u, 4); return f; }

static int in_range(int i, float v)
{
    return (v == v) && v >= table[i].min && v <= table[i].max;     /* v == v: not NaN */
}

/* Save the whole table, so EEPROM always holds one consistent set.
   eeprom_write() skips words that did not change, so this is cheap. */
static void save_all(void)
{
    if (!ee_ok) return;
    for (int i = 0; i < N_PARAMS; i++) {
        eeprom_write(EE_BLOCK, (uint32_t)(i + 1), f2u(*table[i].value));
        watchdog_feed();
    }
    eeprom_write(EE_BLOCK, 0u, PARAM_MAGIC);
}

static void load_defaults(void)
{
    for (int i = 0; i < N_PARAMS; i++) *table[i].value = table[i].def;
}

void params_init(void)
{
    load_defaults();
    ee_ok = (eeprom_init() == 0);
    if (ee_ok && eeprom_read(EE_BLOCK, 0u) == PARAM_MAGIC) {
        for (int i = 0; i < N_PARAMS; i++) {
            float v = u2f(eeprom_read(EE_BLOCK, (uint32_t)(i + 1)));
            if (in_range(i, v)) *table[i].value = v;   /* a bad word keeps its default */
        }
        loaded = 1;
    }
    P.reset = 0.0f;
}

int         params_from_eeprom(void) { return loaded; }
int         params_count(void)       { return N_PARAMS; }
const char *params_name(int i)       { return (i >= 0 && i < N_PARAMS) ? table[i].name : ""; }
float       params_get(int i)        { return (i >= 0 && i < N_PARAMS) ? *table[i].value : 0.0f; }

int params_find(const char *id)
{
    char name[17];
    memcpy(name, id, 16);
    name[16] = '\0';                                  /* a 16-char id has no NUL */
    for (int i = 0; i < N_PARAMS; i++)
        if (strcmp(name, table[i].name) == 0) return i;
    return -1;
}

int params_set(int i, float v)
{
    if (i < 0 || i >= N_PARAMS || !in_range(i, v)) return -1;
    if (table[i].value == &P.reset) {                 /* PARAM_RESET = 1: defaults */
        if (v >= 0.5f) {
            load_defaults();
        }
        P.reset = 0.0f;
        save_all();
        return 0;
    }
    *table[i].value = v;
    save_all();
    return 0;
}