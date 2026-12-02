/*
 * ecu_valves.c - which nozzle valves to open, how to move between patterns,
 *                and whether the valves are doing what they are told.
 *
 * Patterns. Steam enters the rotor from the rim, and a jet on one side only
 * pushes the rotor sideways as well as round. The stages are therefore the
 * symmetric sets of nozzles: one, two opposite, or three at 120 degrees.
 * If a valve has failed closed the same table supplies the best pattern that
 * avoids it, in order of preference, so the machine keeps running derated.
 *
 * Transitions are make-before-break. Going from two nozzles to three means
 * closing TOP and opening LEFT and RIGHT. The new valves are commanded open
 * first, and the old one is released only when their limit switches report
 * open (or a timeout expires). For a moment more nozzles are open than
 * either pattern needs, and the ballast resistor takes the surplus. The
 * other order would leave the turbine on a single nozzle in mid-change, and
 * a constant-power load can stall a turbine that is short of torque.
 *
 * Health. Each valve has an open-limit switch. A valve commanded open that
 * does not report open is marked failed and designed around. A valve
 * commanded closed that still reports open cannot be designed around: the
 * ECU has lost the ability to take that steam away, so it is a trip and the
 * main stop valve closes.
 */
#include "ecu_private.h"

#define B (1u << ECU_VALVE_BOTTOM)
#define T (1u << ECU_VALVE_TOP)
#define L (1u << ECU_VALVE_LEFT)
#define R (1u << ECU_VALVE_RIGHT)

#define MAX_CHOICES 6

/* Preference order for each number of nozzles; 0 ends a row. */
static const uint32_t pattern_table[ECU_NUM_VALVES][MAX_CHOICES] = {
    /* 1 */ { B, T, L, R, 0u, 0u },
    /* 2 */ { B | T,          /* opposite: balanced                     */
              L | R, B | L, B | R,  /* 120 degrees apart                */
              T | L, T | R },       /* 60 degrees apart: last resort    */
    /* 3 */ { B | L | R,      /* 120 degrees apart: balanced            */
              B | T | L, B | T | R, T | L | R, 0u, 0u },
    /* 4 */ { B | T | L | R, 0u, 0u, 0u, 0u, 0u },
};

uint32_t ecu_popcount4(uint32_t mask)
{
    uint32_t n = 0u;
    uint32_t i;

    for (i = 0u; i < (uint32_t)ECU_NUM_VALVES; i++) {
        n += (mask >> i) & 1u;
    }
    return n;
}

uint32_t ecu_valve_pattern(uint32_t stages, uint32_t available_mask, uint32_t *obtained)
{
    uint32_t n = (stages > (uint32_t)ECU_NUM_VALVES) ? (uint32_t)ECU_NUM_VALVES : stages;

    for (; n > 0u; n--) {
        uint32_t k;
        for (k = 0u; k < (uint32_t)MAX_CHOICES; k++) {
            uint32_t mask = pattern_table[n - 1u][k];
            if (mask == 0u) {
                break;
            }
            if ((mask & available_mask) == mask) {
                if (obtained != NULL) {
                    *obtained = n;
                }
                return mask;
            }
        }
    }
    if (obtained != NULL) {
        *obtained = 0u;
    }
    return 0u;
}

void ecu_valves_reset(ecu_valves_t *v)
{
    uint32_t i;

    v->cmd_mask = 0u;
    v->target_mask = 0u;
    v->overlap_ticks = 0u;
    v->failed_closed = 0u;
    v->stuck_open = 0u;
    v->opened_now = 0u;
    for (i = 0u; i < (uint32_t)ECU_NUM_VALVES; i++) {
        v->disagree_ticks[i] = 0u;
        v->ops[i] = 0u;
    }
}

uint32_t ecu_valves_available(const ecu_valves_t *v)
{
    return ECU_ALL_VALVES & ~v->failed_closed;
}

/* The most nozzles the scheduler may ask for: three in normal running (the
 * fourth valve exists for the two-nozzle pattern, not for extra flow), fewer
 * if valves have failed. */
uint32_t ecu_valves_max_stage(const ecu_valves_t *v)
{
    uint32_t n = ecu_popcount4(ecu_valves_available(v));
    return (n > 3u) ? 3u : n;
}

void ecu_valves_step(ecu_valves_t *v, const ecu_config_t *c, uint32_t stages,
                     uint32_t open_fb_mask, uint32_t enable)
{
    const uint32_t fault_ticks = ecu_ms_to_ticks(c, c->valve_fault_ms);
    uint32_t i;

    v->opened_now = 0u;

    if (enable == 0u) {
        v->target_mask = 0u;
        v->cmd_mask = 0u;
        v->overlap_ticks = 0u;
    } else {
        uint32_t target = ecu_valve_pattern(stages, ecu_valves_available(v), NULL);
        uint32_t want, newly;

        if (target != v->target_mask) {
            v->target_mask = target;
            v->overlap_ticks = 0u;
        }

        want = v->cmd_mask | target; /* make ... */
        if (want != target) {
            v->overlap_ticks++;
            if (((open_fb_mask & target) == target) ||
                (v->overlap_ticks >= ecu_ms_to_ticks(c, c->valve_overlap_max_ms))) {
                want = target;       /* ... then break */
            }
        }

        newly = want & ~v->cmd_mask;
        for (i = 0u; i < (uint32_t)ECU_NUM_VALVES; i++) {
            if (((newly >> i) & 1u) != 0u) {
                v->ops[i]++;
                v->opened_now++;
            }
        }
        v->cmd_mask = want;
    }

    /* Command against limit switch, valve by valve. */
    for (i = 0u; i < (uint32_t)ECU_NUM_VALVES; i++) {
        uint32_t bit = 1u << i;
        uint32_t cmd = (v->cmd_mask >> i) & 1u;
        uint32_t fb = (open_fb_mask >> i) & 1u;

        v->disagree_ticks[i] = (cmd != fb) ? ecu_tick_up(v->disagree_ticks[i]) : 0u;
        if (v->disagree_ticks[i] >= fault_ticks) {
            if (cmd != 0u) {
                v->failed_closed |= bit;
            } else {
                v->stuck_open |= bit;
            }
            v->disagree_ticks[i] = 0u;
        }
    }
}
