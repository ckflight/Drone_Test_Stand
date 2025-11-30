/*
 * batt_monitor_priv.h
 *
 *  Created on: Dec 12, 2024
 *      Author: Berkay Özkarhan
 */

#ifndef INC_BATT_MONITOR_BATT_MONITOR_PRIV_H_
#define INC_BATT_MONITOR_BATT_MONITOR_PRIV_H_

// These are private structures for batt_monitor module

#define MATEK_DATA_LEN 10
#define MATEK_DATA_BUFFER_SIZE	32


struct MatekData {
	uint32_t _time;
	float _voltage;
	float _current;
};

struct MatekMessage {
	uint32_t _time;
	unsigned char _data[MATEK_DATA_BUFFER_SIZE];
};

struct Batt_Monitor_Status {
	float _voltage_av;
	float _current_av;
};


#endif /* INC_BATT_MONITOR_BATT_MONITOR_PRIV_H_ */
