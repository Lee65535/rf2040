// SPDX-License-Identifier: MIT
#include "rf_types.h"

const char *rf_status_str(rf_status_t s)
{
    switch (s) {
    case RF_OK:         return "OK";
    case RF_NORESP:     return "NORESP";
    case RF_TIMEOUT:    return "TIMEOUT";
    case RF_OVERFLOW:   return "OVERFLOW";
    case RF_FRAMEERR:   return "FRAMEERR";
    case RF_PARITYERR:  return "PARITYERR";
    case RF_CRCERR:     return "CRCERR";
    case RF_COLLISION:  return "COLLISION";
    case RF_PARAM:      return "PARAM";
    case RF_FIELD_OFF:  return "FIELD_OFF";
    case RF_AUTHERR:    return "AUTHERR";
    case RF_NAK:        return "NAK";
    }
    return "?";
}
