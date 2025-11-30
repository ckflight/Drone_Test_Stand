/*
 * batt_monitor.h
 *
 *  Created on: Dec 10, 2024
 *      Author: Berkay Özkarhan
 */

#ifndef INC_BATT_MONITOR_H_
#define INC_BATT_MONITOR_H_

#include <stdint.h>
#include <stdbool.h>

bool	batt_monitor_init(void);
bool	batt_monitor_insert_msg(const unsigned char* msg, size_t size);
void	batt_monitor_calculate_averages(void);
float	batt_monitor_get_voltage_av(void);
float	batt_monitor_get_current_av(void);
void	batt_monitor_reset(void);

#endif /* INC_BATT_MONITOR_H_ */
