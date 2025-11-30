
/*
 * riedon.c
 *
 *  Created on: Feb 10, 2025
 *      Author: Cenk Keskin
 */

#include "riedon.h"
#include "math.h"
#include "timer.h"

#define ADC_READ_ARRAY_SIZE		512
#define ADC_16BIT				65535
#define VDDA_APPLI				3300U
#define IDLE_OFFSET				0.0f
#define CUTOFF_CORRECTION_PT2 	1.553773974f
#define M_PIf       			3.14159265358979323846f

//todo
#define CALIBRATE_ADC_ZERO		true
#define FILTER_CUTOFF_HZ		500
#define USE_FILTER				true
#define USE_ENTES_CALIBRATION	false

pt2Filter_t lowPassFilter;

//******************** ADC Current Sensor Variables
uint32_t time_start = 0;
uint32_t time_stop = 0;
uint32_t elapsed_time[ADC_READ_ARRAY_SIZE];
uint32_t array_idx = 0;

uint16_t adc_dma_receive_buffer[ADC_READ_ARRAY_SIZE];
float adc_values_float[ADC_READ_ARRAY_SIZE];
float adcf_sum = 0.0f;
float adcf_average_raw = 0.0f;
float adcf_average_calib = 0.0f;


float adc_zero_f = 0.0f;
float calib_multiplier = 1.0f;

bool adc_data_is_ready = false;
float max_adc_val = 0.0f; // start from min
float min_adc_val = 3.3f; // start from max
float adc_pp = 0.0f; // peak to peak value of the differential
bool reset_values = false;

float a_parameter = 8.877f;
float b_parameter = 0.0;
float amp_result = 0.0f;

extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

void riedon_init(void){

	/* Run the ADC calibration in single-ended mode */
	if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_DIFFERENTIAL_ENDED) != HAL_OK)
	{

		Error_Handler();
	}

#if USE_FILTER == true
	const float loopDt = 1000 * 1e-6f;

	const float filter_hz = FILTER_CUTOFF_HZ;


	// Gain could be calculated a little later as it is specific to the pt1/bqrcf2/fkf branches
	 const float gain = riedon_pt2FilterGain(filter_hz, loopDt);

	 riedon_pt2FilterInit(&lowPassFilter, gain);
#endif

	// Start adc
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma_receive_buffer, ADC_READ_ARRAY_SIZE);
	adc_data_is_ready = false;

	// Sensor idle is 1.65 IDLE_OFFSET
	// Calculate difference to 1.65 for calibration
	#if CALIBRATE_ADC_ZERO == true

	while(adc_data_is_ready == false);

    SCB_InvalidateDCache_by_Addr((uint32_t *) &adc_dma_receive_buffer[ADC_READ_ARRAY_SIZE], ADC_READ_ARRAY_SIZE+512);

	// calibrate adc idle value
	for(int i = 0; i < ADC_READ_ARRAY_SIZE; i++){
		adc_values_float[i] = 3.3f * calib_multiplier * adc_dma_receive_buffer[i] / (float)ADC_16BIT;

		adcf_sum += adc_values_float[i];
	}

	adc_zero_f = adcf_sum / ADC_READ_ARRAY_SIZE;

	adcf_sum = 0.0f;
	adc_data_is_ready = false;
	#endif

}

void riedon_sample_adc(void){
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma_receive_buffer, ADC_READ_ARRAY_SIZE);
	adc_data_is_ready = false;
}

bool riedon_is_adc_data_ready(void){
	return adc_data_is_ready;
}

void riedon_calculate(void){

	SCB_InvalidateDCache_by_Addr((uint32_t *) &adc_dma_receive_buffer[ADC_READ_ARRAY_SIZE], ADC_READ_ARRAY_SIZE+512);

	// Adc samples ADC_READ_ARRAY_SIZE and takes average of them
	// Main loop is running at 40 Hz so we will have 40 data in a sec where each data is average of ADC_READ_ARRAY_SIZE
	// Calculate average
	for(int i = 0; i < ADC_READ_ARRAY_SIZE; i++){
		adc_values_float[i] = 3.3f * (adc_dma_receive_buffer[i] / (float)ADC_16BIT);

		riedon_adc_range_finder(adc_values_float[i]);

		adcf_sum += adc_values_float[i];
	}

	// Calculate raw average
	adcf_average_raw = ((adcf_sum / (float)ADC_READ_ARRAY_SIZE));
	adcf_sum = 0.0f;

	// Add calibration value
	adcf_average_calib = fabs(adcf_average_raw - adc_zero_f);

#if USE_FILTER == true

	// Filter works but when pwm duty of motor is changed it settles to the current slower.
	// So either use a higher cutoff value like above 300Hz or unuse it.
	// Filter adc value
	adcf_average_calib = riedon_pt2FilterApply(&lowPassFilter, adcf_average_calib);
#endif

	adcf_average_calib /= 0.0025;

#ifdef USE_ENTES_CALIBRATION

	// The amp results are compared with entes results on an excel sheet and a,b parameters are calculated
	// to calibrate them. Our objective is to make riedon sensor give accurate results like entes does.

	float amp1 = fabs(adcf_average_calib)*a_parameter + b_parameter;

	amp_result = amp1;


#else
	amp_result = 0.0f;
#endif
	adc_data_is_ready = false;

	// Reset max min values for the next measurement
	if(reset_values){
		max_adc_val = 0.0f;
		min_adc_val = 0.0f;
		reset_values = false;
	}

}

// This amp result which is calibrated according to entes sensor.
float riedon_get_amp_result(void){
	return amp_result;
}

float riedon_get_adcf_average(void){
	return adcf_average_calib;
}

float riedon_get_adc_min(void){
	return min_adc_val;
}

float riedon_get_adc_max(void){
	return max_adc_val;
}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){

	adc_data_is_ready = true;

	HAL_ADC_Stop_DMA(&hadc1);

	time_stop = TIME_GetMicroSec();

	elapsed_time[array_idx++] = time_stop - time_start;

	if(array_idx >= ADC_READ_ARRAY_SIZE){
		array_idx = 0;
	}
	UNUSED(elapsed_time);


}


void riedon_adc_range_finder(float data){

	if(data <= min_adc_val){
		min_adc_val = data;
	}

	if(data >= max_adc_val){
		max_adc_val = data;
	}

	adc_pp = (max_adc_val -  min_adc_val) * 1000.0f; //

}

float riedon_pt1FilterGain(float f_cut, float dT)
{
    float omega = 2.0f * M_PIf * f_cut * dT;
    return omega / (omega + 1.0f);
}

float riedon_pt2FilterGain(float f_cut, float dT)
{
    // shift f_cut to satisfy -3dB cutoff condition
    return riedon_pt1FilterGain(f_cut * CUTOFF_CORRECTION_PT2, dT);
}

void riedon_pt2FilterInit(pt2Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->state1 = 0.0f;
    filter->k = k;
}

void riedon_pt2FilterUpdateCutoff(pt2Filter_t *filter, float k)
{
    filter->k = k;
}

float riedon_pt2FilterApply(pt2Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state = filter->state + filter->k * (filter->state1 - filter->state);
    return filter->state;
}
