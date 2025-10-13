#include "nrf.h"
#include "data_packing.h"
#include "board_config.h"
#include "urf_ble_peripheral.h"
#include "urf_timer.h"

uint8_t packet_id = 0;
uint8_t data_packet[128];

uint8_t data_ecg_ch[96];
uint8_t data_hrv_ch[24];
uint8_t data_rr_ch[24];
uint8_t data_imu_ch[24];

uint8_t param_send_id = 0;
int bin_send_id = 0;

enum param_sends
{
	param_batt_bpm = 0,
	param_sdnn,
	param_skin_res,
	param_lastRR,
	param_imu_acc,
	param_imu_gyro,
	param_imu_steps,
	param_pnn_bins,
	param_end,
	param_emg_spectrum
};


float encode_acc(float acc)
{
	float shift = 0, dA = 0, coeff = 1;
	float am = acc;
	if(am < 0) am = -am;
	if(am < 2)
	{
		shift = 0;
		dA = 0;
		coeff = 25.0;
	}
	else if (am < 12)
	{
		shift = 50;
		dA = 2.0;
		coeff = 5.0;
	}
	else 
	{
		shift = 100;
		dA = 12.0;
		coeff = 2.0;
	}
	float res = shift + (am - dA) * coeff;
	if(acc < 0) res = -res;
	return res;
}


uint8_t encode_16_8(int val) //encodes signed 16 bit int into unsigned 8 bit with progressive scaling
{
	int vp = val;
	if(vp < 0) vp = -vp;
	if(vp > 32767) vp = 32767;
	vp>>=1;
	int pow4 = 0;
	while(vp >= (1<<(pow4*2))) pow4++;
	int div = 1<<(pow4*2);
	float res = (float)vp / (float)div; //between 0.25 and 1.0, stricly less than 1
	res -= 0.25; //now between 0 and 0.75
	if(res < 0) res = 0; //for zero case
	//and now we have 4 bits to encode res, 3 bits go for pow2 and one for sign
	int rr = res*20.0f + 0.5f;
	if(rr > 15) rr = 15; //precaution, in fact never should be
	if(val < 0) pow4 |= 0b1000;
	return (pow4<<4) | rr;
}
int decode_8_16(uint8_t val) //decodes 8-bit compressed value into signed 16 bit
{
	int pow4 = (val>>4)&0b111;
	int is_negative = val>>7;
	int rr = val&0xF;
	float r1 = 1<<(pow4*2);
	float r2 = rr;
	return 2*r1 * (0.25f + r2/20.0f) * (1 - 2*is_negative);
}
int data_prepare_ble_conn()
{
    return 20;
}

uint8_t *data_get_packet_r32()
{
	return data_packet;
}
uint8_t *data_get_packet_r64()
{
	return data_packet;
}
uint8_t *data_get_packet_ble_adv() 
{
	return data_packet;
}
uint8_t *data_get_ble_ecg_ch()
{
	return data_ecg_ch;
}
uint8_t *data_get_ble_rr_ch()
{
	return data_rr_ch;
}
uint8_t *data_get_ble_hrv_ch()
{
	return data_hrv_ch;
}
uint8_t *data_get_ble_imu_ch()
{
	return data_imu_ch;
}