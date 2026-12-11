#include "nrf.h"
#include "adc_read.h"
#include "fft_opt.h"
#include "fast_math.h"

uint16_t adc_buf[16];
uint16_t res_buf[16];
volatile uint8_t has_new_data = 0;
volatile uint8_t is_batt_measure = 0;
volatile uint16_t batt_measurement = 0;

ADC_PIN_CONFIG_REG conf_emg;

// ---- Sample clock ----
// Every EMG sample is started from SAADC_IRQHandler (TASKS_SAMPLE on RESULTDONE), so sampling
// stops whenever the CPU is halted - a flash word write halts it for up to 338 us, a page erase
// for up to 89.7 ms - or the interrupt is held off, and then carries on as if no time had passed.
// So that the stream's sample index stays on real time, each chunk end is timestamped with
// TIMER2 (urf_timer's 1 MHz clock, which keeps counting while the CPU is halted) and the chunk
// periods that went unsampled are added to the chunk index. The main loop turns that into a gap
// in the sample index, which receivers handle like lost samples.
#define ADC_CHUNK_US 7168      // nominal chunk period: 8 samples x 128 x (TACQ 5 us + 2 us conversion)
#define ADC_PAUSE_MIN_US 1000  // a chunk this much longer than usual: the sample clock stopped
#define ADC_CLOCK_WRAP 1000000 // TIMER2 clears every second (urf_timer.c), so pauses must be < 1 s

static volatile uint32_t res_chunk = 0;     // chunk-period index of the chunk in res_buf
static uint32_t chunk_next = 0;             // index the next chunk gets
static uint32_t chunk_t_last = 0;           // TIMER2 count at the previous chunk end
static uint8_t chunk_t_valid = 0;
static uint32_t chunk_period_us16 = ADC_CHUNK_US * 16; // measured chunk period, 1/16 us
static int32_t chunk_pause_us = 0;          // unsampled time not yet added to the index (+-half a period)

// Called at each EMG chunk end, from the interrupt. Gives the chunk its index and returns 1, or
// returns 0 for a chunk that has a pause of half a period or more inside it: its samples aren't
// evenly spaced, so no single index fits them, and its period becomes part of the gap instead.
static int adc_clock_chunk_end(void)
{
	NRF_TIMER2->TASKS_CAPTURE[3] = 1; // CC[3] is not used by urf_timer
	uint32_t t = NRF_TIMER2->CC[3];
	uint32_t pause = 0;
	uint32_t per = chunk_period_us16 >> 4;
	if(chunk_t_valid)
	{
		uint32_t dt = (t + ADC_CLOCK_WRAP - chunk_t_last) % ADC_CLOCK_WRAP;
		if(dt > per + ADC_PAUSE_MIN_US)
			pause = dt - per;
		else if(dt > per / 2)
		{
			// follow the real period (conversion time, interrupt overhead) slowly
			chunk_period_us16 += ((int32_t)(dt * 16) - (int32_t)chunk_period_us16) / 64;
			if(chunk_period_us16 < ADC_CHUNK_US * 16 * 3 / 4) chunk_period_us16 = ADC_CHUNK_US * 16 * 3 / 4;
			if(chunk_period_us16 > ADC_CHUNK_US * 16 * 5 / 4) chunk_period_us16 = ADC_CHUNK_US * 16 * 5 / 4;
		}
	}
	chunk_t_last = t;
	chunk_t_valid = 1;
	uint32_t this_chunk = chunk_next++;
	// whole periods that went unsampled; the rest (under half a period) carries over, so the
	// index stays within half a chunk period of real time
	chunk_pause_us += (int32_t)pause;
	if(chunk_pause_us >= (int32_t)(per / 2))
	{
		uint32_t skip = ((uint32_t)chunk_pause_us + per / 2) / per;
		chunk_next += skip;
		chunk_pause_us -= (int32_t)(skip * per);
	}
	if(pause >= per / 2)
		return 0;
	res_chunk = this_chunk;
	return 1;
}

void adc_init()
{
	NRF_SAADC->ENABLE = 1;
	NRF_SAADC->CH[0].PSELP = adc_ain4;
	NRF_SAADC->CH[0].PSELN = adc_ain_nc;
	conf_emg.fields.RESP = 0;
	conf_emg.fields.RESN = 1; //pulldown
	conf_emg.fields.GAIN = adc_gain_1_6;
	conf_emg.fields.MODE_DIFF = 0;
	conf_emg.fields.REF_VDD4 = 0;
	conf_emg.fields.TACQ = adc_taq_5us;
	conf_emg.fields.BURST = 1;
	NRF_SAADC->CH[0].CONFIG = conf_emg.value;	
	NRF_SAADC->RESOLUTION = adc_res_14;
//	NRF_SAADC->OVERSAMPLE = adc_oversample_256x; //(5us + 2us) x 256 oversample -> ~558 Hz sample rate
	NRF_SAADC->OVERSAMPLE = adc_oversample_128x; //(5us + 2us) x 128 oversample -> ~1116 Hz sample rate
	NRF_SAADC->SAMPLERATE = 0; //control from task
	ADC_INT_REG intcfg;
	intcfg.value = 0;
	intcfg.fields.END = 1;
//	intcfg.fields.DONE = 1;
	intcfg.fields.RESULTDONE = 1;
	NRF_SAADC->INTEN = intcfg.value;
	NRF_SAADC->RESULT.PTR = adc_buf;
	NRF_SAADC->RESULT.MAXCNT = 8;
	NVIC_EnableIRQ(SAADC_IRQn);
	NRF_SAADC->EVENTS_STARTED = 0;
	NRF_SAADC->TASKS_START = 1;
	while(!NRF_SAADC->EVENTS_STARTED) ;
	NRF_SAADC->TASKS_SAMPLE = 1;
}

volatile int batt_skip_cnt = 999; //so we will read battery right after start

void SAADC_IRQHandler()
{
	if(NRF_SAADC->EVENTS_RESULTDONE && !NRF_SAADC->EVENTS_END)
	{
		NRF_SAADC->EVENTS_RESULTDONE = 0;
		NRF_SAADC->TASKS_SAMPLE = 1;
	}
//	NRF_SAADC->EVENTS_END = 0;
//	NRF_SAADC->EVENTS_DONE = 0;
//	NRF_SAADC->EVENTS_RESULTDONE = 0;
	if(NRF_SAADC->EVENTS_END)
	{
		NRF_SAADC->EVENTS_END = 0;
		NRF_SAADC->EVENTS_RESULTDONE = 0;
		if(!is_batt_measure)
		{
			if(adc_clock_chunk_end())
			{
				for(int x = 0; x < 8; x++)
					res_buf[x] = adc_buf[x];
				has_new_data = 1;
			}
			batt_skip_cnt++;
			if(batt_skip_cnt > 1000)
			{
				batt_skip_cnt = 0;
				is_batt_measure = 1;
				NRF_SAADC->CH[0].PSELP = adc_ain5;
				conf_emg.fields.TACQ = adc_taq_20us;
				NRF_SAADC->CH[0].CONFIG = conf_emg.value;	
				NRF_SAADC->OVERSAMPLE = adc_oversample_off;
				NRF_SAADC->RESULT.PTR = adc_buf+8;
				NRF_SAADC->RESULT.MAXCNT = 1;
			}
			else
			{
				NRF_SAADC->RESULT.PTR = adc_buf;
				NRF_SAADC->RESULT.MAXCNT = 8;
			}
			NRF_SAADC->EVENTS_STARTED = 0;
			NRF_SAADC->TASKS_START = 1;
			while(!NRF_SAADC->EVENTS_STARTED) ;
			NRF_SAADC->TASKS_SAMPLE = 1;
			
	//		NRF_SAADC->TASKS_SAMPLE = 1;
	//		NRF_SAADC->TASKS_START = 1;
		}
		else
		{
			is_batt_measure = 0;
			batt_measurement = adc_buf[8];
			NRF_SAADC->CH[0].PSELP = adc_ain4;
			conf_emg.fields.TACQ = adc_taq_5us;
			NRF_SAADC->CH[0].CONFIG = conf_emg.value;	
			NRF_SAADC->OVERSAMPLE = adc_oversample_128x;
			NRF_SAADC->RESULT.PTR = adc_buf;
			NRF_SAADC->RESULT.MAXCNT = 8;
			NRF_SAADC->EVENTS_STARTED = 0;
			NRF_SAADC->TASKS_START = 1;
			while(!NRF_SAADC->EVENTS_STARTED) ;
			NRF_SAADC->TASKS_SAMPLE = 1;
			
	//		NRF_SAADC->TASKS_SAMPLE = 1;
	//		NRF_SAADC->TASKS_START = 1;
		}
	}
}

uint8_t adc_has_data()
{
	return has_new_data;	
}

int adc_get_chunk(int16_t *raw_data, uint32_t *chunk_index)
{
	// the interrupt replaces res_buf: take the samples and their index together
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if(!has_new_data)
	{
		__set_PRIMASK(primask);
		return 0;
	}
	for(int x = 0; x < 8; x++)
		raw_data[x] = res_buf[x];
	*chunk_index = res_chunk;
	has_new_data = 0;
	__set_PRIMASK(primask);
	return 8;
}

int adc_get_data(int16_t *raw_data, float *sp_data)
{
	uint32_t chunk_index;
//	float bufX[16];
//	float bufYr[16];
//	float bufYi[16];
//	for(int x = 0; x < 8; x++)
//		bufX[x] = res_buf[x];
	
//	fft8_real(bufX, bufYr, bufYi);
//	for(int x = 0; x < 4; x++)
//		sp_data[x] = sqrt_f(bufYr[x]*bufYr[x] + bufYi[x]*bufYi[x]);
	return adc_get_chunk(raw_data, &chunk_index);
}
uint32_t adc_read_battery()
{
	if(batt_measurement == 0) return 3600; //before we make the first reading, return something that won't trigger low power shutdown
	int bat_mv = batt_measurement * 0.65918f;// / 16.384 * 0.6 * 6 * 3
	return bat_mv;
}

