/**
 * @file command.h
 * @brief Line-based ASCII commands on USART3 (terminated by '\n' or '\r').
 *        Replies start with "#OK" / "#ERR" / "#..." so they never mix with CSV.
 *        Parameter / calibration changes only in IDLE, READY or STOP.
 */
#ifndef COMMAND_H
#define COMMAND_H

#include "app/app_params.h"

void command_init(app_params_t *params, bool params_from_flash);

/** Drain received bytes and execute complete lines (non-blocking). */
void command_poll(void);

/** Execute one command line (exposed for tests). */
void command_execute(char *line);

#endif /* COMMAND_H */
