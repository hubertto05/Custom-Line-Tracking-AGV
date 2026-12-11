/**
 * @file telemetry.h
 * @brief CSV telemetry over USART3 (non-blocking, rate below the control loop)
 *        plus asynchronous event lines. Every non-CSV line starts with '#'.
 *
 * Profiles (first column):
 *   F  full set (default 25 Hz; <= ~50 Hz at 115200 baud)
 *   S  wheel speed loop only (PI tests, up to 100 Hz)
 *   L  line sensing / EKF only (calibration, up to 100 Hz)
 * Column names and scale factors are printed in a "#H,<profile>,..." header.
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

typedef enum { TELEM_FULL = 0, TELEM_SPEED = 1, TELEM_LINE = 2 } telem_profile_t;

void telemetry_init(uint8_t rate_hz);
void telemetry_configure(uint8_t rate_hz, telem_profile_t profile);
uint8_t telemetry_rate_hz(void);
telem_profile_t telemetry_profile(void);
void telemetry_print_header(void);

/** Call once after every control step: emits a CSV line when due. */
void telemetry_after_step(void);

/** Print pending mission events and calibration notices. */
void telemetry_service(void);

/** Helper for other modules: send a NUL-terminated line (adds "\r\n"). */
void telemetry_send_line(const char *line);

#endif /* TELEMETRY_H */
