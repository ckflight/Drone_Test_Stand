/*
 * batt_monitor.c
 *
 *  Created on: Dec 11, 2024
 *      Author: Berkay Özkarhan
 */

#include <string.h>
#include <stdlib.h>

#include "batt_monitor.h"
#include "batt_monitor_priv.h"
#include "main.h"

#define PRIVATE static
#define PUBLIC

typedef struct MatekData			MatekData_t;
typedef struct Batt_Monitor_Status	Batt_Monitor_Status_t;
typedef struct MatekMessage			MatekMessage_t;

Batt_Monitor_Status_t	__status;
MatekMessage_t			__msg_array[MATEK_DATA_LEN];
PRIVATE MatekData_t 	__matek_data[MATEK_DATA_LEN];
PRIVATE uint8_t 		__matek_data_counter;

PRIVATE void 	_reset_internal(void)
{
	memset(__matek_data, 0, sizeof(__matek_data));
	__matek_data_counter = 0;
}

PRIVATE float 	_matek_get_voltage(const MatekData_t* ptr)
{
	return ptr->_voltage;
}

PRIVATE float 	_matek_get_current(const MatekData_t* ptr)
{
	return ptr->_current;
}

PRIVATE bool 	_parse_single_message(const MatekMessage_t* raw, MatekData_t* md)
{
	if(*(raw->_data) != '$')
		return false;

	char* cr_lf_location = strstr((const char*)raw->_data, "\r\n");
	if(!cr_lf_location)
		return false;

	char buffer[50] = {};
	uint8_t size_cpy = cr_lf_location - (const char*)raw->_data - 1; // remove \r\n

	strncpy(buffer, (const char*)raw->_data + 1, size_cpy);

	float extracted_voltage = 0.f;
	float extracted_current = 0.f;

	char *token;
	token = strtok(buffer, ",");
	extracted_voltage = token ? atof(token) : -4.4444f;

	token = strtok(NULL, ",");
	extracted_current = token ? atof(token) : -5.5555f;

	md->_voltage = extracted_voltage;
	md->_current = extracted_current;

	return true;
}

PRIVATE uint8_t	_parse_matek_messages_internal(void)
{
	uint8_t parsed_messages = 0;
	for(size_t i = 0; i < MATEK_DATA_LEN; ++i) {
		MatekData_t md = {};
		if(_parse_single_message(&__msg_array[i], &md)) {
			md._time = __msg_array[i]._time;
			__matek_data[i] = md;
			++parsed_messages;
		}
	}

	return parsed_messages;
}

PRIVATE float	_batt_monitor_get_average_voltage(void)
{
	float sum_voltage = 0.f;
	for(size_t i = 0; i < MATEK_DATA_LEN; ++i) {
		sum_voltage += _matek_get_voltage(&__matek_data[i]);
	}

	return sum_voltage / MATEK_DATA_LEN;
}

PRIVATE float 	_batt_monitor_get_average_current(void)
{
	float sum_current = 0.f;
	for(size_t i = 0; i < MATEK_DATA_LEN; ++i) {
		sum_current += _matek_get_current(&__matek_data[i]);
	}

	return sum_current / MATEK_DATA_LEN;
}

PUBLIC bool	batt_monitor_init(void)
{
	_reset_internal();
	return true;
}

PUBLIC bool	batt_monitor_insert_msg(const unsigned char* msg, size_t size)
{
	if(!msg || size > MATEK_DATA_BUFFER_SIZE)
		return false;

	if(__matek_data_counter < MATEK_DATA_LEN) {
		__msg_array[__matek_data_counter]._time = HAL_GetTick();
		memcpy(__msg_array[__matek_data_counter]._data, msg, size);
		__matek_data_counter++;
		return true;
	}

	return false;

}

PUBLIC void	batt_monitor_calculate_averages(void)
{
	(void)_parse_matek_messages_internal();
	__status._voltage_av = _batt_monitor_get_average_voltage();
	__status._current_av = _batt_monitor_get_average_current();
}

PUBLIC float	batt_monitor_get_voltage_av(void)
{
	return __status._voltage_av;
}

PUBLIC float	batt_monitor_get_current_av(void)
{
	return __status._current_av;
}

PUBLIC void	batt_monitor_reset(void)
{
	_reset_internal();
}








