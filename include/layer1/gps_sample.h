#ifndef LAYER1_GPS_SAMPLE_H
#define LAYER1_GPS_SAMPLE_H

#include <stdint.h>

#define GPS_STATUS_FIX_VALID          (1U << 0)
#define GPS_STATUS_DATE_VALID         (1U << 1)
#define GPS_STATUS_TIME_VALID         (1U << 2)
#define GPS_STATUS_TIME_RESOLVED      (1U << 3)
#define GPS_STATUS_DIFFERENTIAL       (1U << 4)
#define GPS_STATUS_HEADING_VALID      (1U << 5)

typedef enum
{
    GPS_FIX_NONE = 0,
    GPS_FIX_DEAD_RECKONING = 1,
    GPS_FIX_2D = 2,
    GPS_FIX_3D = 3,
    GPS_FIX_GNSS_DEAD_RECKONING = 4,
    GPS_FIX_TIME_ONLY = 5
} gps_fix_type_t;

/* Integer wire-scale units are retained at the Layer 1 boundary to avoid
 * precision loss and unnecessary soft-float work on RV32I. Layer 2 performs
 * explicit SI conversion when consuming the sample. */
typedef struct
{
    uint64_t timestamp_received_us;
    uint32_t sequence;
    uint32_t i_tow_ms;

    int32_t longitude_deg_e7;
    int32_t latitude_deg_e7;
    int32_t height_ellipsoid_mm;
    int32_t height_msl_mm;
    uint32_t horizontal_accuracy_mm;
    uint32_t vertical_accuracy_mm;

    int32_t velocity_north_mm_s;
    int32_t velocity_east_mm_s;
    int32_t velocity_down_mm_s;
    int32_t ground_speed_mm_s;
    int32_t heading_motion_deg_e5;
    uint32_t speed_accuracy_mm_s;
    uint32_t heading_accuracy_deg_e5;
    uint16_t position_dop_centi;

    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t fix_type;
    uint8_t satellites_used;
    uint8_t carrier_solution;
    uint8_t reserved;
    uint32_t status_flags;
} gps_sample_t;

#endif /* LAYER1_GPS_SAMPLE_H */
