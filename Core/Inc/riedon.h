
#include "main.h"
#include "stdbool.h"

#define IMPLEMENT_ADC false

typedef struct pt2Filter_s {
    float state;
    float state1;
    float k;
} pt2Filter_t;

void riedon_init(void);
void riedon_sample_adc(void);
bool riedon_is_adc_data_ready(void);
void riedon_calculate(void);
float riedon_get_adcf_average(void);
float riedon_get_amp_result(void);
float riedon_get_adc_min(void);
float riedon_get_adc_max(void);
void riedon_adc_range_finder(float data);
float riedon_pt1FilterGain(float f_cut, float dT);
float riedon_pt2FilterGain(float f_cut, float dT);
void riedon_pt2FilterInit(pt2Filter_t *filter, float k);
void riedon_pt2FilterUpdateCutoff(pt2Filter_t *filter, float k);
float riedon_pt2FilterApply(pt2Filter_t *filter, float input);
#if IMPLEMENT_ADC == true
void MX_ADC1_Init(void);
void MX_DMA_Init(void);
#endif
