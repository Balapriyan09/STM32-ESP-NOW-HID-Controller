/*
 * pin_probe.c - pure logic of the keypad wiring finder (see pin_probe.h). Host-tested.
 */
#include "pin_probe.h"
#include <string.h>

PinProbe g_pin_probe;

void PinProbe_Init(PinProbe *p, uint8_t n)
{
    (void)memset(p, 0, sizeof(*p));
    p->n = (n > PROBE_MAX_PINS) ? (uint8_t)PROBE_MAX_PINS : n;
    p->last_a = PROBE_NO_PIN;
    p->last_b = PROBE_NO_PIN;
    p->cand_a = PROBE_NO_PIN;
    p->cand_b = PROBE_NO_PIN;
    p->armed = true;
    p->last_text[0] = '-';
    for (uint8_t i = 0U; i < PROBE_KEYS; i++) { p->pair_a[i] = PROBE_NO_PIN; p->pair_b[i] = PROBE_NO_PIN; }
    for (uint8_t i = 0U; i < 4U; i++) { p->row_line[i] = PROBE_NO_PIN; }
    for (uint8_t i = 0U; i < 3U; i++) { p->col_line[i] = PROBE_NO_PIN; }
}

void PinProbe_SetName(PinProbe *p, uint8_t i, const char *name)
{
    if (i >= PROBE_MAX_PINS) { return; }
    (void)strncpy(p->name[i], name, 4U);
    p->name[i][4] = '\0';
}

static char *Put(char *d, const char *s)
{
    while (*s != '\0') { *d++ = *s++; }
    return d;
}

static bool PairHas(const PinProbe *p, uint8_t key, uint8_t line)
{
    return (p->pair_a[key] == line) || (p->pair_b[key] == line);
}

/* the single line shared by all keys listed (or PROBE_NO_PIN) */
static uint8_t CommonLine(const PinProbe *p, const uint8_t *keys, uint8_t count)
{
    uint8_t found = PROBE_NO_PIN;

    for (uint8_t line = 0U; line < p->n; line++)
    {
        bool all = true;
        for (uint8_t i = 0U; i < count; i++)
        {
            if (!PairHas(p, keys[i], line)) { all = false; }
        }
        if (all)
        {
            if (found != PROBE_NO_PIN) { return PROBE_NO_PIN; }     /* ambiguous */
            found = line;
        }
    }
    return found;
}

static bool Solve(PinProbe *p)
{
    uint8_t rows[4], cols[3];
    uint8_t used = 0U;

    for (uint8_t r = 0U; r < 4U; r++)
    {
        const uint8_t k[3] = { (uint8_t)(r * 3U), (uint8_t)(r * 3U + 1U), (uint8_t)(r * 3U + 2U) };
        rows[r] = CommonLine(p, k, 3U);
    }
    for (uint8_t c = 0U; c < 3U; c++)
    {
        const uint8_t k[4] = { c, (uint8_t)(c + 3U), (uint8_t)(c + 6U), (uint8_t)(c + 9U) };
        cols[c] = CommonLine(p, k, 4U);
    }

    for (uint8_t i = 0U; i < 4U; i++)
    {
        if ((rows[i] == PROBE_NO_PIN) || ((used & (1U << rows[i])) != 0U)) { return false; }
        used |= (uint8_t)(1U << rows[i]);
    }
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if ((cols[i] == PROBE_NO_PIN) || ((used & (1U << cols[i])) != 0U)) { return false; }
        used |= (uint8_t)(1U << cols[i]);
    }

    /* every key must really connect its row line with its column line */
    for (uint8_t k = 0U; k < PROBE_KEYS; k++)
    {
        if (!PairHas(p, k, rows[k / 3U]) || !PairHas(p, k, cols[k % 3U])) { return false; }
    }

    {
        char *d = p->rows_text;
        for (uint8_t i = 0U; i < 4U; i++)
        {
            p->row_line[i] = rows[i];
            if (i != 0U) { *d++ = ' '; }
            d = Put(d, p->name[rows[i]]);
        }
        *d = '\0';
        d = p->cols_text;
        for (uint8_t i = 0U; i < 3U; i++)
        {
            p->col_line[i] = cols[i];
            if (i != 0U) { *d++ = ' '; }
            d = Put(d, p->name[cols[i]]);
        }
        *d = '\0';
    }
    return true;
}

static void Cycle(PinProbe *p)
{
    uint8_t cnt = 0U, a = PROBE_NO_PIN, b = PROBE_NO_PIN;

    for (uint8_t i = 0U; i < p->n; i++)
    {
        for (uint8_t j = (uint8_t)(i + 1U); j < p->n; j++)
        {
            bool hit = (((p->cur[i] >> j) & 1U) != 0U) || (((p->cur[j] >> i) & 1U) != 0U);
            if (hit) { cnt++; a = i; b = j; }
        }
    }

    p->cycles++;
    if (p->learn_key == 0U) { p->solved = 0U; }

    if (cnt == 0U)
    {
        p->armed = true;
        p->stable = 0U;
        p->cand_a = PROBE_NO_PIN; p->cand_b = PROBE_NO_PIN;
        p->last_a = PROBE_NO_PIN; p->last_b = PROBE_NO_PIN;
        p->last_text[0] = '-'; p->last_text[1] = '\0';
        return;
    }

    if (cnt > 1U)                                   /* several keys (or a short) */
    {
        p->armed = false;
        p->stable = 0U;
        p->last_a = PROBE_NO_PIN; p->last_b = PROBE_NO_PIN;
        p->last_text[0] = '?'; p->last_text[1] = '\0';
        if (p->learn_key < PROBE_KEYS) { p->error = (uint8_t)PROBE_ERR_MULTIPLE_KEYS; }
        return;
    }

    /* exactly one pair */
    p->last_a = a; p->last_b = b;
    {
        char *d = p->last_text;
        d = Put(d, p->name[a]);
        *d++ = '-';
        d = Put(d, p->name[b]);
        *d = '\0';
    }

    if ((a == p->cand_a) && (b == p->cand_b))
    {
        if (p->stable < 255U) { p->stable++; }
    }
    else
    {
        p->cand_a = a; p->cand_b = b; p->stable = 1U;
    }

    if ((p->stable == 3U) && p->armed && (p->learn_key < PROBE_KEYS))
    {
        bool dup = false;

        for (uint8_t k = 0U; k < p->learn_key; k++)
        {
            if ((p->pair_a[k] == a) && (p->pair_b[k] == b)) { dup = true; }
        }
        p->armed = false;                           /* one key per press */

        if (dup)
        {
            p->error = (uint8_t)PROBE_ERR_DUPLICATE_PAIR;
        }
        else
        {
            p->pair_a[p->learn_key] = a;
            p->pair_b[p->learn_key] = b;
            p->learn_key++;
            p->error = (uint8_t)PROBE_ERR_NONE;

            if (p->learn_key == PROBE_KEYS)
            {
                if (Solve(p)) { p->solved = 1U; }
                else { p->error = (uint8_t)PROBE_ERR_NOT_A_MATRIX; }
            }
        }
    }
}

void PinProbe_Feed(PinProbe *p, uint8_t drive, uint8_t low_mask)
{
    if (drive >= p->n) { return; }

    p->cur[drive] = (uint8_t)(low_mask & (uint8_t)~(1U << drive));

    if (drive == (uint8_t)(p->n - 1U)) { Cycle(p); }
}
