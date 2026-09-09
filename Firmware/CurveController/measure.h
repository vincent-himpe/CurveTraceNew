#ifndef MEASURE_H
#define MEASURE_H
/*
 * measure.h - the marker measurement table and its ping-pong interlock.
 *
 * At each marker, on the one Y step Selected_Trace names, four quantities are
 * recorded. Two are known because we drove them - the DAC words - and two are
 * read back through the analog multiplexer:
 *
 *   Marker1_YDrive    YDAC word at that point        (driven, not sampled)
 *   Marker1_YReturn   Base_Return through the mux    (sampled)
 *   Marker1_XDrive    XDAC word at that point        (driven, not sampled)
 *   Marker1_XReturn   Collector_Return through the mux (sampled)
 *   ... and the same four for marker 2.
 *
 * One ADC reading per field, so a full column takes four fields. In alternate
 * channel mode both columns are filled, which takes eight - every slot is
 * sampled once on each channel, at the same X positions, so the two columns are
 * directly comparable.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------ mux ---------*/

/* Multiplexer positions. Two more are addressable if they are ever wired. */
typedef enum {
    MUX_BASE_RETURN      = 0,
    MUX_COLLECTOR_RETURN = 1
} MuxPosition;

/* ---------------------------------------------------------- the table -----*/

typedef struct {
    uint16_t Marker1_YDrive;
    uint16_t Marker1_YReturn;
    uint16_t Marker1_XDrive;
    uint16_t Marker1_XReturn;
    uint16_t Marker2_YDrive;
    uint16_t Marker2_YReturn;
    uint16_t Marker2_XDrive;
    uint16_t Marker2_XReturn;
} MeasColumn;

typedef struct {
    MeasColumn Channel_A;
    MeasColumn Channel_B;
} MeasTable;

/*
 * The stable half of the ping-pong. Only written while Table_Ready is 0, and
 * only read by Process_Table while it is 1, so no tearing and no locking.
 */
extern MeasTable Meas_Table;

/*
 * 1 once a full sweep of the ADC slots has landed in Meas_Table.
 *
 * The interlock, both directions: acquisition will not start a new sweep while
 * this is set, and Process_Table is the only thing that clears it. Forget to
 * clear it and measurement stops - which is the intended failure, rather than
 * calculating on a half-filled table.
 */
extern volatile uint8_t Table_Ready;

/*
 * Called with a complete Meas_Table. Defined by the application. Must clear
 * Table_Ready when it is done with the data; the next collection starts then.
 */
void Process_Table(void);

/*
 * Which channel column the last completed table covers. In A or B mode only
 * that one column is refreshed and the other holds whatever it last had; in
 * alternate mode both are refreshed every cycle.
 */
extern volatile uint8_t Meas_BothChannels;

#ifdef __cplusplus
}
#endif

#endif /* MEASURE_H */
