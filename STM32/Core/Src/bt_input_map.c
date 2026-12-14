/*
 * bt_input_map.c - see bt_input_map.h. Pure functions: no state, no allocation, no blocking.
 */
#include "bt_input_map.h"

uint16_t BtMap_LogicalId(uint8_t internal_id)
{
    switch (internal_id)
    {
        case BT_INT_PB4:  return BT_LID_PB4;
        case BT_INT_PB5:  return BT_LID_PB5;
        case BT_INT_PC14: return BT_LID_PC14;
        case BT_INT_PC15: return BT_LID_PC15;
        default:          return (internal_id < 12U) ? (uint16_t)internal_id : BT_LID_INVALID;
    }
}

uint8_t BtMap_InternalId(uint16_t logical_id)
{
    switch (logical_id)
    {
        case BT_LID_PB4:  return (uint8_t)BT_INT_PB4;
        case BT_LID_PB5:  return (uint8_t)BT_INT_PB5;
        case BT_LID_PC14: return (uint8_t)BT_INT_PC14;
        case BT_LID_PC15: return (uint8_t)BT_INT_PC15;
        default:          return (logical_id < 12U) ? (uint8_t)logical_id : 0xFFU;
    }
}

BtMenuAction BtMap_DpadMenuAction(uint8_t id)
{
    switch (id)
    {
        case BT_KEY_DPAD_LEFT:   return BT_MENU_LEFT;
        case BT_KEY_DPAD_UP:     return BT_MENU_UP;
        case BT_KEY_DPAD_DOWN:   return BT_MENU_DOWN;
        case BT_KEY_DPAD_RIGHT:  return BT_MENU_RIGHT;
        case BT_KEY_DPAD_CENTER: return BT_MENU_OK;
        default:                 return BT_MENU_NONE;
    }
}

bool BtMap_IsPadInput(uint8_t id)
{
    switch (id)
    {
        case BT_KEY_DPAD_LEFT: case BT_KEY_DPAD_UP: case BT_KEY_DPAD_DOWN:
        case BT_KEY_DPAD_CENTER: case BT_KEY_DPAD_RIGHT:
        case BT_KEY_LTRIG_UP: case BT_KEY_RTRIG_UP:
        case BT_KEY_SWITCH_1: case BT_KEY_SWITCH_2:
        case BT_INT_PB4: case BT_INT_PB5: case BT_INT_PC15:
            return true;
        default:
            return false;
    }
}

bool BtMap_LogicalDown(uint16_t down_mask, uint16_t logical_id)
{
    uint8_t id = BtMap_InternalId(logical_id);

    return (id < 16U) && ((down_mask & (uint16_t)(1U << id)) != 0U);
}

uint16_t BtMap_PadButtons(uint16_t m)
{
    uint16_t b = 0U;

    /* d-pad: single keys */
    if (BtMap_LogicalDown(m, BT_KEY_DPAD_LEFT))   { b |= BT_BTN_DPAD_LEFT; }
    if (BtMap_LogicalDown(m, BT_KEY_DPAD_UP))     { b |= BT_BTN_DPAD_UP; }
    if (BtMap_LogicalDown(m, BT_KEY_DPAD_DOWN))   { b |= BT_BTN_DPAD_DOWN; }
    if (BtMap_LogicalDown(m, BT_KEY_DPAD_CENTER)) { b |= BT_BTN_DPAD_CENTER; }
    if (BtMap_LogicalDown(m, BT_KEY_DPAD_RIGHT))  { b |= BT_BTN_DPAD_RIGHT; }

    /* Four independent trigger directions: never require paired contacts. */
    if (BtMap_LogicalDown(m, BT_KEY_LTRIG_UP))  { b |= BT_BTN_LTRIG_UP; }
    if (BtMap_LogicalDown(m, BT_LID_PB4))       { b |= BT_BTN_LTRIG_DOWN; }
    if (BtMap_LogicalDown(m, BT_KEY_RTRIG_UP))  { b |= BT_BTN_RTRIG_UP; }
    if (BtMap_LogicalDown(m, BT_LID_PB5))       { b |= BT_BTN_RTRIG_DOWN; }

    /* Keypad IDs 1 and 4 are independent switches, not a combined switch. */
    if (BtMap_LogicalDown(m, BT_KEY_SWITCH_1))  { b |= BT_BTN_SWITCH_1; }
    if (BtMap_LogicalDown(m, BT_KEY_SWITCH_2))  { b |= BT_BTN_SWITCH_2; }

    /* PC15: independent button (level: switch closed to GND). */
    if (BtMap_LogicalDown(m, BT_LID_PC15)) { b |= BT_BTN_PC15; }

    return b;
}

void BtMap_StickAxes(const int16_t ch_val[4], const uint8_t src_ch[4], int16_t out[4])
{
    uint8_t seen = 0U;
    bool ok = true;

    for (uint8_t k = 0U; k < 4U; k++)
    {
        if ((src_ch[k] > 3U) || ((seen & (1U << src_ch[k])) != 0U)) { ok = false; break; }
        seen |= (uint8_t)(1U << src_ch[k]);
    }

    if (ok)
    {
        for (uint8_t k = 0U; k < 4U; k++) { out[k] = ch_val[src_ch[k]]; }   /* X, Y = left stick; Z, Rz = right */
    }
    else
    {
        out[0] = ch_val[0]; out[1] = ch_val[1]; out[2] = ch_val[2]; out[3] = ch_val[3];   /* roll pitch thr yaw */
    }
}

void BtMap_InvertAxes(int16_t axis[6], uint32_t mask)
{
    for (uint8_t i = 0U; i < 6U; i++)
    {
        if ((mask & (1UL << i)) != 0U)
        {
            int32_t v = -(int32_t)axis[i];
            axis[i] = (int16_t)((v > 1000) ? 1000 : ((v < -1000) ? -1000 : v));
        }
    }
}
