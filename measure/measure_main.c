//------------------------------------------------------------------------------------------------------------------------------
//  Copyright (C) 2021, WESS-Global Inc., All Rights Reserved.
//
//  The information contained herein is confidential property of WESS-Global Inc. The use, copying, transfer or disclosure of
//  such information is prohibited except by express written agreement with WESS-Global Co.,LTD
//
//  $ Date: 2020-07-13 12:00:00 +0900 $
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Includes
//------------------------------------------------------------------------------------------------------------------------------
// chipset
#include "compiler_defs.h"
#include "C8051F120_defs.h"
// sys
#include "sys_def.h"
// bsp
#include "bsp_main.h"
#include "flash_main.h"
#include "uart_main.h"
#include "gpio_main.h"
#include "mem_main.h"
#include "btn_main.h"
#include "adc_main.h"
#include "dac_main.h"
#include "dly_main.h"
#include "pcd_main.h"
// app
#include "app_main.h"
#include "data_main.h"
#include "modbus_main.h"
#include "prtc_main.h"
// screen
#include "screen_main.h"
// measure
#include "measure_analyze.h"
#include "measure_temperature.h"
// disp
#include "disp_main.h"
// menu
#include "menu_box.h"
#include "menu_measure.h"
#include "menu_output.h"
#include "menu_quick.h"
#include "menu_engineer.h"
#include "menu_test.h"
// self
#include "measure_main.h"

#include "modbus_main.h"
//------------------------------------------------------------------------------------------------------------------------------
//  Global variables
//------------------------------------------------------------------------------------------------------------------------------
//U08 lMsr_cAvrg;					// Raw Data Count for Average // OLD: unsigned char NUM_AD_AVG_UC_G[4];


//------------------------------------------------------------------------------------------------------------------------------
//  Local variables
//------------------------------------------------------------------------------------------------------------------------------
LS_MEAS lMsr;

code U08 lMsr_aTvg[MnMSR_TVG_IDX_MAX][60] = {
	{	  1,   4,   8,  12,  16,  20,  24,  28,  32,  36,  40,  44,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,  92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,    
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
	{	  1,   7,  10,  13,  16,  20,  24,  28,  32,  36,  40,  44,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,  92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
	{	  1,  14,  16,  18,  20,  22,  24,  28,  32,  36,  40,  44,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,  92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,    
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
	{	  1,  18,  20,  22,  24,  26,  28,  30,  32,  36,  40,  44,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,  92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
	{	  1,  22,  24,  26,  28,  30,  32,  34,  36,  38,  40,  44,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,  92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
	{	  1,  26,  28,  30,  32,  34,  36,  38,  40,  42,  44,  46,  48,  52,  56,  60,  64,  68,  72,  76,
		 80,  84,  88,	92,  96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 148, 152, 156,
		160, 164, 168, 172, 176, 180, 184, 188, 192, 196, 200, 204, 208, 212, 216, 220, 224, 228, 232, 236,		},
};

U08 lMsr_smooth[70];
U08 lMsr_smooth_tmp[70];

// Waveform Log (WAVELOG_ENTRY_SIZE, WAVELOG_ENTRY_MAX in measure_main.h)
#define WAVELOG_WAVE_SIZE		50
#define WAVELOG_META_SIZE		10
#define WAVELOG_INTERVAL_SEC	180		// 3 minutes

static U16 lWaveLog_sec = 0;
static U08 lWaveLog_fSaveCh1 = 0;
static U08 lWaveLog_fSaveCh2 = 0;
static U08 lWaveLog_gain_cnt[51];	// CH2 auto_gain frequency (index 0~50)
static U08 lWaveLog_gain_1st = 0;	// 1st most frequent gain
static U08 lWaveLog_gain_1st_cnt = 0;	// 1st most frequent count
static U08 lWaveLog_gain_2nd = 0;	// 2nd most frequent gain
static U08 lWaveLog_gain_2nd_cnt = 0;	// 2nd most frequent count
static U08 lWaveLog_gain_avg = 0;	// Average gain in 5-min window
static U16 lWaveLog_gain_sum = 0;	// Sum for average calculation
static U16 lWaveLog_gain_num = 0;	// Count for average calculation
// CH1 analysis (computed from gAd_data before CH2 overwrites)
static U08 lCh1_Slope;
static U08 lCh1_MinVolt;
static U08 lCh1_MaxVolt;
static U08 lCh1_EchoVolt;
static U16 lCh1_MinIdx;
static U16 lCh1_MaxIdx;

//------------------------------------------------------------------------------------------------------------------------------
//  Local Funtions
//------------------------------------------------------------------------------------------------------------------------------
void MsrCfg_SetTx(U08 set)
{
    U08 old = SFRPAGE;

    SFRPAGE = CONFIG_PAGE;

	// TR
    switch(set)
    {
        case 0:     lMsr.tr_step = 1;    break; //old - TR: 1, ES: 2
        case 1:     lMsr.tr_step = 2;    break; //old - TR: 2, ES: 2
        case 2:     lMsr.tr_step = 3;    break; //old - TR: 2, ES: 2
        case 3:     lMsr.tr_step = 4;    break; //old - TR: 3, ES: 3
        case 4:     lMsr.tr_step = 5;    break; //old - TR: 3, ES: 3
    }

	// ES (Echo Strength)
	switch(set)		// 19.08.22 pter  level 2 -> 5
	{
		case 0:     _GIO_VC_A3 = 1;   _GIO_VC_A2 = 0;   _GIO_VC_A1 = 1;   _GIO_VC_A0 = 1;   break; //old - TR: 1, ES: 2
		case 1:     _GIO_VC_A3 = 1;   _GIO_VC_A2 = 0;   _GIO_VC_A1 = 1;   _GIO_VC_A0 = 1;   break; //old - TR: 2, ES: 2
		case 2:     _GIO_VC_A3 = 1;   _GIO_VC_A2 = 0;   _GIO_VC_A1 = 1;   _GIO_VC_A0 = 1;   break; //old - TR: 2, ES: 2
		case 3:     _GIO_VC_A3 = 1;   _GIO_VC_A2 = 0;   _GIO_VC_A1 = 1;   _GIO_VC_A0 = 1;   break; //old - TR: 3, ES: 3
		case 4:     _GIO_VC_A3 = 0;   _GIO_VC_A2 = 1;   _GIO_VC_A1 = 1;   _GIO_VC_A0 = 1;   break; //old - TR: 3, ES: 3
	}

    SFRPAGE = old;
}

// OLD: void HW_Set(void) 
void MsrCfg_HwAll(void) 
{
	U08 old = SFRPAGE;

	SFRPAGE = CONFIG_PAGE;

	SBIT_MSR_GAIN = GIO_SET_HI;		// 1: 100k, 0: 47K

	MsrCfg_SetTx(MSR_ES_S01);


	if(lMsr.freq < MnMSR_FREQ_500K)		SBIT_MSR_BPF = 1; 
	else                    			SBIT_MSR_BPF = 0; 


	SFRPAGE = old;
}

void MsrCfg_AdcTiming(void) 
{
	F32 dmy_0, dmy_1;
	U32 dummy;

	dmy_1 = lMsr.veloc;
	dmy_0 = (100.0 * 2.0 * 10000000.0) / (SYS_CLK * dmy_1);

	dummy = dmy_0;
	lMsr.dly10cm_h = dummy / 2560;
	lMsr.dly10cm_l = (dummy % 2560) / 10;

	dmy_1 = lMsr.veloc;
	dmy_0 = (10.0 * 120.0 * 10000.0) / dmy_1;	// 1480m/s  1Cm = 13.5135us

	SFRPAGE = TMR2_PAGE;
	TMR2CF = 0x08;

	RCAP2H = (655360 - dmy_0) / 2560;
	RCAP2L = ((655360 - dmy_0) / 10) - (RCAP2H * 256);

	TF2 = 0;
	TMR2H = RCAP2H;
	TMR2L = RCAP2L;

	//////////	ADC0 set : SPS, CH, Start of Conversion Mode(Timer2 overflow)	//////////
	SFRPAGE = ADC0_PAGE;
	ADC0CF = 0x98;		// SAR CLK : 2.5 MHz
	AMX0SL = 7;
	ADC0CN = 0x8D;		//0xCD
}


void MsrCfg_CalcSos(void)      // Sound Of Speed
{
	F32 dmy_0, dmy_1;

	//-------------- temperature correction --------------//
	// c = 1410+ temp_c*4.6 - temp_c*temp_c*0.055 + temp_c*temp_c*0.00029*temp_c;

	if(gTp_deg < -250 || gTp_deg > 1000)
	    gTp_deg = 200;

	dmy_0 = gTp_deg / 10.0;
	dmy_1 = 1410 + dmy_0 * 4.6 - dmy_0 * dmy_0 * 0.055 + dmy_0 * dmy_0 * 0.00029 * dmy_0;

	lMsr.veloc = dmy_1;   // SOS
}

void MsrCfg_TxClk(U08 tx_cnt) 
{
	SFRPAGE = CONFIG_PAGE;

	switch(MnMSR_GetFreq())
	{
		case MnMSR_FREQ_130K: // 130 kHz
			while(tx_cnt)
			{
				
				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();
				
				GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				DLY_001usec();
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;

				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();

				GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				DLY_001usec();
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;

				tx_cnt--;
			}
			GIO_PORT_TXCLK = GIO_TXCLK_OFF;
			break;

		case MnMSR_FREQ_160K: // 160 kHz
			while(tx_cnt) 
			{

				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();

				GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				DLY_001usec();
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;

				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();

				GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				DLY_001usec();
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;

				tx_cnt--;
			}
			GIO_PORT_TXCLK = GIO_TXCLK_OFF;
			break;

		case MnMSR_FREQ_270K: // 270 kHz
			while(tx_cnt) 
			{

				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();	
				//_nop_();		_nop_();        _nop_();

		        GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();

		        GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        tx_cnt--;
		    }
		    GIO_PORT_TXCLK = GIO_TXCLK_OFF;
		    break;

		case MnMSR_FREQ_380K: // 380 kHz
		    while(tx_cnt) 
		    {
#if 0
				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();
#endif
		        GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();
	
#if 0
				GIO_PORT_TXCLK = GIO_TXCLK_OFF;
				_nop_();		_nop_();        _nop_();
				//_nop_();		_nop_();        _nop_();
#endif
		        GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();


		        tx_cnt--;

			
		    }
			
		    GIO_PORT_TXCLK = GIO_TXCLK_OFF;
		    break;
			
		case MnMSR_FREQ_500K: // 500 kHz
		    while (tx_cnt) 
		    {
		        GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        tx_cnt--;
		    }
		    GIO_PORT_TXCLK = GIO_TXCLK_OFF;
		    break;

		case MnMSR_FREQ_620K: // 620 kHz
		    while(tx_cnt)
		    {
		        GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        tx_cnt--;
		    }
		    GIO_PORT_TXCLK = GIO_TXCLK_OFF;
		    break;

		case MnMSR_FREQ_750K: // 750 kHz
		    while (tx_cnt) 
		    {
		        GIO_PORT_TXCLK = GIO_TXCLK_ON1;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        _nop_();        _nop_();    _nop_();

		        GIO_PORT_TXCLK = GIO_TXCLK_ON2;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
				SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;	SBIT_P6_B6 = 0;
		        SBIT_P6_B6 = 0;
		        _nop_();        _nop_();        _nop_();

		        tx_cnt--;
		    }
		    GIO_PORT_TXCLK = GIO_TXCLK_OFF;
		    break;
	}
}

// OLD: void Transmission(unsigned char Sel_Tx_UC_L) 
void MsrCfg_ProcTx(U08 tx_sel) 
{
	U08 tx_num;
	U08 old = SFRPAGE;

	MsrCfg_SetTx(MSR_ES_S01);	// Echo St/regth

	if(MnMSR_GetFreq() < MnMSR_FREQ_380K)	tx_num = (lMsr.tr_step * 5) + 5;
	else									tx_num = (lMsr.tr_step + 2) * 5; 

	lMsr.tvg_idx = 0;
	MEAS_SetDacTvg();

	SFRPAGE = TIMER01_PAGE;
	TH0 = 0xFE;
	TL0 = 0xAD;
	TR0 = 1;                      // TVG curve

	SFRPAGE = PCA0_PAGE;
	PCA0CN = 0x40;	//CR = 1;     // Tx interval

	ES0 = 0;

	if(tx_sel == MSR_TX_RUN)
		MsrCfg_TxClk(tx_num);

	ES0 = 1;

	SFRPAGE = old;
}

void MsrCfg_Dly10cm(void) 
{
    U08 pca0l = 0;
    U08 pca0h = 0;

    SFRPAGE = PCA0_PAGE;

    while(pca0l < lMsr.dly10cm_l || pca0h < lMsr.dly10cm_h)	// 10Cm hold
    {
    	pca0l = PCA0L;
    	pca0h = PCA0H;
    }
}

// OLD: void End_of_Capture(void) 
void MsrCfg_EndCapture(void) 
{
	SFRPAGE = PCA0_PAGE;
	PCA0CN = 0x00;				//CR = 0;
	SFRPAGE = TIMER01_PAGE;
	TR0 = 0;

	DAC_WriteVal(0);
}


//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Access Local Variables
//------------------------------------------------------------------------------------------------------------------------------
// Get
S16 MEAS_GetSgThick(void)		{	return lMsr.sg_thick;		}
U08 MEAS_GetFgAdc(U08 ch)		{	return lMsr.fAdc_full[ch];	}
U08 MEAS_GetCtAvrg(void)		{	return lMsr.cAvrg;			}
F32 MEAS_GetVeloc(void)			{	return lMsr.veloc;			}
// Set

U16 MEAS_GetTvg(U08 num, U08 idx)
{
	if( (idx < 0) || (idx > 59))
		return 0;

	return lMsr_aTvg[num][idx];
}

//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Public
//------------------------------------------------------------------------------------------------------------------------------
void MEAS_CfgSens(U08 idx) 
{
	if((idx >= 0) && (idx <= 3))		lMsr.intv = MnMSR_GetIntv();
	if((idx >= 0) && (idx <= 4))		lMsr.freq = MnMSR_GetFreq();
}

void MEAS_InitVari(void)
{
	lMsr.fAdc_full[APP_CH_1] = FALSE;
	lMsr.fAdc_full[APP_CH_2] = FALSE;
	lMsr.cIntv = 0;
	lMsr.sg_thick  = 0;

	// WaveLog MRAM init (magic number check)
	if(MEM_ReadWord(MEM_MRAM, M_ADDR_WAVELOG_MAGIC) != 0xA5A5)
	{
		MEAS_WaveLog_Clear();
		MEM_WriteWord(MEM_MRAM, M_ADDR_WAVELOG_MAGIC, 0xA5A5);
	}
}

void MEAS_SetDacTvg(void)		// TVG: Time Variable Gain
{
	U08 tvg = MnEGN_GetTvgNumb();
	U08 amp;
	U32 gain = 0;

	// Determine gain value based on channel and state
	
	
	
	if(lMsr.fauto_gain)
		amp = lMsr.auto_calib;           // During Auto Gain search
	else
		amp = MnMSR_GetAmp();            // CH1 or CH2 with fAdc_full=FALSE

    lMsr.tvg_idx++;

    if(lMsr.tvg_idx > 59)
    	lMsr.tvg_idx = 59;

#if 1
	if(tvg >= MnMSR_TVG_IDX_MAX)
		tvg = MnMSR_TVG_I00_IDLE;

	if	(MnEGN_GetFTvgCst())	gain = MnEGN_GetCstTvg(lMsr.tvg_idx) * amp;
	else						gain = lMsr_aTvg[tvg][lMsr.tvg_idx] * amp;
#else
	if(!MnEGN_GetFgTvgSel())	tvg= MnMSR_TVG_I06_CST;

	if(tvg >= MnMSR_TVG_IDX_MAX)
		tvg = MnMSR_TVG_I00_IDLE;

	switch(tvg)
	{
		case MnMSR_TVG_I06_CST:
		case MnMSR_TVG_I00_IDLE:
		default:
			if(MnEGN_GetFTvgCst())		gain = MnEGN_GetCstTvg(lMsr.tvg_idx) * amp;
			else						gain = lMsr_aTvg[tvg][lMsr.tvg_idx] * amp;
			break;
	}
#endif
	if(gain > 2000)
		gain = 2000;
		
	DAC_WriteVal(gain);
}

void MEAS_CfgThreshold(U08 ch)
{
	U08 trhd_mod = MnMSR_GetTrhdMod();
	U08 trhd_per = MnMSR_GetTrhdPer();
	U08 trhd_fix = MnMSR_GetTrhdFix();
	U08 save_per = trhd_per;

	if(trhd_mod == MnMSR_TRHD_MOD_AUTO)
	{
		if(!_SBIT_BTN_UP)
		{
			MnMSR_SetTrhdPer(trhd_per + MnMSR_TRHD_PCT_STP);

			if(MnMSR_GetTrhdPer() > MnMSR_TRHD_PCT_MAX)
				MnMSR_SetTrhdPer(MnMSR_TRHD_PCT_MAX);
		}

		if(!_SBIT_BTN_DOWN)
		{
			MnMSR_SetTrhdPer(trhd_per - MnMSR_TRHD_PCT_STP);

			if(MnMSR_GetTrhdPer() < MnMSR_TRHD_PCT_MIN)
				MnMSR_SetTrhdPer(MnMSR_TRHD_PCT_MIN);
		}
	}
	else
	{
		if(!_SBIT_BTN_UP)
		{
			if(trhd_fix > 200)		MnMSR_SetTrhdFix(220);
			else					MnMSR_SetTrhdFix(trhd_fix + 20);
		}

		if(!_SBIT_BTN_DOWN)
		{
			if(trhd_fix < 40)		MnMSR_SetTrhdPer(20);
			else					MnMSR_SetTrhdFix(trhd_fix - 20);
		}
	}

	ANZ_CalcTrshd(ch);
	SCRN_ProcDisp();

	FLS_WriteAll();
	BTN_DelayMsec(300);

	if(save_per != MnMSR_GetTrhdPer())
		MsANL_SetFgTimWin(ch, FALSE);
}

F32 MEAS_CalcFeet2Meter(U16 feet)
{
	return (feet * MSR_CALC_F2M_CONST) + 0.5;
}

F32 MEAS_CalcMeter2Feet(U16 meter)
{
	return (meter * MSR_CALC_M2F_CONST) + 0.5;
}

void MEAS_ResetFlag(U08 ch)
{
	lMsr.fAdc_full[ch] = 0;
	lMsr.cIntv = 0;

	MsANL_ResetFlag(ch);

	ANZ_SetEmptyPct(110);
}

void MEAS_SetOpr(U08 ch)
{
	U08 unit = MnMSR_GetUnit();
	U08 oper = MnMSR_GetOper();

	switch(oper)
	{
		case MnMSR_OPER_LEVEL:
			if(unit == MnMSR_UNIT_FEET)		lMsr.sg_thick = MsANL_GetLevelFt(ch);
			else							lMsr.sg_thick = MsANL_GetLevelMt(ch);
			break;

		case MnMSR_OPER_DISTA:
		default:
			if(unit == MnMSR_UNIT_FEET)		lMsr.sg_thick = MsANL_GetDistaFt(ch);
			else							lMsr.sg_thick = MsANL_GetDistaMt(ch);
			break;
	}
}

void MEAS_PrcEcho(U08 ch)
{
	MsTPR_CalcVal();

	MsrCfg_HwAll();
	MsANL_ResetTimer(ch);

	MsrCfg_CalcSos();
	//MDB_PrcMain();
	MsrCfg_AdcTiming();
	MsrCfg_ProcTx(MSR_TX_RUN);
	MsrCfg_Dly10cm();

	ADC_PrcEcho(ch, FALSE);  // No MRAM save - gAd_data[] used directly
	//MDB_PrcMain();
	MsrCfg_EndCapture();
}

void MEAS_PrcSub1(U08 ch)
{
	if(MsANL_GetCtEcho(ch) > lMsr.cAvrg)
	{
		MsANL_SetCtEcho(ch, 1);
		lMsr.fAdc_full[ch] = TRUE;
	}

	MEAS_PrcEcho(ch);

	if(gTd_f_en == FALSE)
		DSP_SetBuff(220, gAd_data, 0, MsANL_GetEmpty());


	ES0 = 0;

	ANZ_ChkEcho_Level(ch);

	if(MnOUT_GetProtocol() == MnOUT_PROT_MDBS)
	    ES0 = 1;

	SFRPAGE = UART0_PAGE;
	RI0 = 0;

	if(PCD_GetFgRun()==TRUE || MsANL_GetFgEcoDly(ch)==TRUE || MsANL_GetFgEcoChk(ch)==FALSE)
	{
		return;
	}


	ADC_WriteRaw(ch);

	ADC_AvrgRaw(ch,FALSE);

	//MDB_PrcMain();
	ADC_ProcSmooth(ch, MnEGN_GetSmthCnt(), MnEGN_GetSmthRng());

	ANZ_CalcTrshd(ch);
}

void MEAS_ProcMain(void)
{
	U08 fTest = MnMSR_GetFgTest();

	// CH1 variables
	U08 fEco_dtt_ch1;
	S16 dist_1st_ch1;
	S16 dist_mod_ch1;

	// CH2 variables
	U08 fEco_dtt_ch2;
	S16 dist_1st_ch2;
	S16 dist_mod_ch2;

	// MRAM load variables
	U16 i;
	U32 base_addr;

	if(fTest)	lMsr.cAvrg = 1;
	else		lMsr.cAvrg = MnEGN_GetAdcNumb();

	lMsr.intv = MnMSR_GetIntv();
	lMsr.freq = MnMSR_GetFreq();

	if(++lMsr.cIntv < lMsr.intv)
		return;

	if(PCD_GetFgRun()==TRUE)
		return;


	lMsr.cIntv = 0;

	// Waveform Log: 5-minute timer
	lWaveLog_sec += lMsr.intv;
	if(lWaveLog_sec >= WAVELOG_INTERVAL_SEC)
	{
		lWaveLog_sec = 0;
		lWaveLog_fSaveCh1 = 1;
		lWaveLog_fSaveCh2 = 1;
	}

	//==========================================================================
	// CH1: User Gain - normal measurement (먼저 실행)
	//==========================================================================
	lMsr.current_ch = APP_CH_1;
	lMsr.fauto_gain = 0;
	MEAS_PrcSub1(APP_CH_1);




	// CH1 analysis from averaged gAd_data (before CH2 overwrites)
	{
		S16 epos = MsANL_GetDist1st(APP_CH_1);
		U08 mn = 255, mx = 0;
		U16 j;

		if(epos > 10 && epos < ADC_DATA_MAX - 10)
		{
			for(j = epos - 10; j < (U16)epos; j++)
			{
				if(gAd_data[j] < mn) { mn = gAd_data[j]; lCh1_MinIdx = j; }
			}
			for(j = epos; j < (U16)epos + 10; j++)
			{
				if(gAd_data[j] > mx) { mx = gAd_data[j]; lCh1_MaxIdx = j; }
			}
			lCh1_Slope = (mx > mn) ? (mx - mn) : 0;
			lCh1_MinVolt = mn;
			lCh1_MaxVolt = mx;
			lCh1_EchoVolt = gAd_data[epos];
		}
	}

	

	MDB_PrcMain();




	if(PCD_GetFgRun()==TRUE || MsANL_GetFgEcoDly(APP_CH_1)==TRUE)
		return;

	if(MsANL_GetFgEcoChk(APP_CH_1)==TRUE)
	{
		MsANL_ProcSignal(APP_CH_1);

		// Get CH1 values after signal processing
		fEco_dtt_ch1 = MsANL_GetFgEcoDtt(APP_CH_1);
		dist_1st_ch1 = MsANL_GetDist1st(APP_CH_1);
		dist_mod_ch1 = MsANL_GetDistMod(APP_CH_1);

		if(lMsr.fAdc_full[APP_CH_1])
		{
			if(fEco_dtt_ch1)
			{
				if(MsANL_GetFgTimWin(APP_CH_1))	MsANL_TrackingSignal(APP_CH_1);
				else							ANZ_SetTw(APP_CH_1);
			}
		}
		else
		{
			if(MsANL_GetCtEcho(APP_CH_1) <= 3)
			{
				MsANL_CheckErr(APP_CH_1);
				return;
			}

			MsANL_SetDistMod(APP_CH_1, dist_1st_ch1);
		}

		if(fTest)
		{
			MsANL_SetDistaMt(APP_CH_1, dist_1st_ch1);
		}
		else
		{
			if(dist_mod_ch1 != 0)
				ANZ_CalcDamp(APP_CH_1);
		}

		MsANL_CalcLevel(APP_CH_1);
		MsANL_CheckErr(APP_CH_1);
	}
	else
	{
		MsANL_CheckErr(APP_CH_1);
		return;
	}


	// Waveform Log: Save CH1 (gAd_data has CH1 averaged data now)
	if(lWaveLog_fSaveCh1)
	{
		MEAS_WaveLog_Save(APP_CH_1);
		lWaveLog_fSaveCh1 = 0;
	}


	//MEAS_SaveAvgWave(APP_CH_1);



#if 1
	//==========================================================================
	// CH2: Auto Gain - search and measure with optimal waveform (나중 실행)
	//==========================================================================

	lMsr.current_ch = APP_CH_2;

	// CH2: Echo counter management (reset when > cAvrg)
	if(MsANL_GetCtEcho(APP_CH_2) > lMsr.cAvrg)
	{
		MsANL_SetCtEcho(APP_CH_2, 1);
		lMsr.fAdc_full[APP_CH_2] = TRUE;
	}
	if(lMsr.fAdc_full[APP_CH_2])
	{
		// fAdc_full = TRUE: Auto Gain 검색 (21회)
		lMsr.fauto_gain = 1;
		MEAS_AutoGain_Search(APP_CH_2);
		ADC_LoadFromMRAM(APP_CH_2);


		// Clear remaining gAd_data (1100~2199) to prevent garbage data
		{
			U16 i;
			U16 max_idx = ADC_GetMaxIdx();
			for(i = max_idx; i < ADC_DATA_MAX; i++)
				gAd_data[i] = 0;
		}
	
		if(gTd_f_en == FALSE)
			DSP_SetBuff(220, gAd_data, 0, MsANL_GetEmpty());

	}
	else
	{
		// fAdc_full = FALSE: CH1 gain으로 1회만 측정 (Auto Gain 검색 안 함)
		lMsr.fauto_gain = 0;
		MEAS_AutoGain_DoMeasure(APP_CH_2);
	
		if(gTd_f_en == FALSE)
			DSP_SetBuff(220, gAd_data, 0, MsANL_GetEmpty());

	}

	ANZ_ChkEcho_Level(APP_CH_2);

	if(MsANL_GetFgEcoChk(APP_CH_2)==TRUE)
	{
		// CH2: Profile averaging + smoothing (same as CH1)
		ADC_WriteRaw(APP_CH_2);
		//MDB_PrcMain();
		ADC_AvrgRaw(APP_CH_2,FALSE);
		ADC_ProcSmooth(APP_CH_2, MnEGN_GetSmthCnt(), MnEGN_GetSmthRng());

		ANZ_CalcTrshd(APP_CH_2);

		// Save CH2 averaged+smoothed waveform to MRAM
		//MEAS_SaveAvgWave(APP_CH_2);



		MsANL_ProcSignal(APP_CH_2);

		// Get CH2 values after signal processing
		fEco_dtt_ch2 = MsANL_GetFgEcoDtt(APP_CH_2);
		dist_1st_ch2 = MsANL_GetDist1st(APP_CH_2);
		dist_mod_ch2 = MsANL_GetDistMod(APP_CH_2);

		if(lMsr.fAdc_full[APP_CH_2])
		{
			if(fEco_dtt_ch2)
			{
				if(MsANL_GetFgTimWin(APP_CH_2))	MsANL_TrackingSignal(APP_CH_2);
				else							ANZ_SetTw(APP_CH_2);
			}
		}
		else
		{
			if(MsANL_GetCtEcho(APP_CH_2) <= 3)
			{
				MsANL_CheckErr(APP_CH_2);
				return;
			}

			MsANL_SetDistMod(APP_CH_2, dist_1st_ch2);
		}

		if(fTest)
		{
			MsANL_SetDistaMt(APP_CH_2, dist_1st_ch2);
		}
		else
		{
			if(dist_mod_ch2 != 0)
				ANZ_CalcDamp(APP_CH_2);
		}

		MsANL_CalcLevel(APP_CH_2);
	}
	MsANL_CheckErr(APP_CH_2);

	// Waveform Log: Accumulate CH2 auto_gain frequency (per cAvrg cycle)
	if(lMsr.auto_gain <= 50)
	{
		lWaveLog_gain_cnt[lMsr.auto_gain]++;
		lWaveLog_gain_sum += lMsr.auto_gain;
		lWaveLog_gain_num++;
	}

	// Compute 1st/2nd most frequent when count reaches cAvrg
	if(lWaveLog_gain_num >= MnEGN_GetAdcNumb())
	{
		U08 gi;
		lWaveLog_gain_1st = 0;  lWaveLog_gain_1st_cnt = 0;
		lWaveLog_gain_2nd = 0;  lWaveLog_gain_2nd_cnt = 0;

		for(gi = 1; gi <= 50; gi++)
		{
			if(lWaveLog_gain_cnt[gi] > lWaveLog_gain_1st_cnt)
			{
				lWaveLog_gain_1st_cnt = lWaveLog_gain_cnt[gi];
				lWaveLog_gain_1st = gi;
			}
		}
		for(gi = 1; gi <= 50; gi++)
		{
			if(gi == lWaveLog_gain_1st) continue;
			if(lWaveLog_gain_cnt[gi] > lWaveLog_gain_2nd_cnt)
			{
				lWaveLog_gain_2nd_cnt = lWaveLog_gain_cnt[gi];
				lWaveLog_gain_2nd = gi;
			}
		}
		if(lWaveLog_gain_num > 0)
			lWaveLog_gain_avg = (U08)(lWaveLog_gain_sum / lWaveLog_gain_num);
		else
			lWaveLog_gain_avg = 0;

		// Reset
		for(gi = 0; gi <= 50; gi++)
			lWaveLog_gain_cnt[gi] = 0;
		lWaveLog_gain_sum = 0;
		lWaveLog_gain_num = 0;
	}

	// Waveform Log: Save CH2 (gAd_data has CH2 averaged data now)
	if(lWaveLog_fSaveCh2)
	{
		MEAS_WaveLog_Save(APP_CH_2);
		lWaveLog_fSaveCh2 = 0;
	}
#endif

	// Load averaged waveform from MRAM to gAd_data for LCD display
	// AutoGain ON (1): Load CH2, AutoGain OFF (0): Load CH1


	if(MnTST_GetGloval_fCnt()==FALSE)
	{
		ADC_AvrgRaw(APP_CH_1,TRUE);
		ADC_ProcSmooth(APP_CH_1, MnEGN_GetSmthCnt(), MnEGN_GetSmthRng());
	}
	else
	{
		ADC_AvrgRaw(APP_CH_2,TRUE);
		ADC_ProcSmooth(APP_CH_2, MnEGN_GetSmthCnt(), MnEGN_GetSmthRng());
	
	}



#if 0

	for(i = 0; i < ADC_DATA_MAX; i++)
	{
		gAd_data[i] = MEM_ReadByte(MEM_MRAM, base_addr + i);
		if((i & 0x3F) == 0)	// Every 64 bytes
			MDB_PrcMain();
	}
#endif
#if 0


	if(!MnTST_GetGloval_fCnt())
		return;
	// Update LCD display buffer with averaged waveform
	if(gTd_f_en == FALSE)
		DSP_SetBuff(220, gAd_data, 0, MsANL_GetEmpty());
#endif
}


//------------------------------------------------------------------------------------------------------------------------------
//  Waveform Log Functions (Ring Buffer, 5-minute interval)
//------------------------------------------------------------------------------------------------------------------------------
// Save averaged+smoothed waveform to MRAM (full 2200 bytes)
// Must be called while gAd_data[] still holds the averaged data
void MEAS_SaveAvgWave(U08 ch)
{
	U16 i;
	U32 base_addr;



	if(MnTST_GetGloval_fCnt())
	{
		if(ch==APP_CH_1)
			return;
	}
	else
	{
		if(ch==APP_CH_2)
			return;

	}

	if(ch == APP_CH_1)
		base_addr = M_ADDR_AVG_CH1_START;
	else
		base_addr = M_ADDR_AVG_CH2_START;

	// Save full gAd_data[2200] to MRAM
	for(i = 0; i < ADC_DATA_MAX; i++)
	{
		MEM_WriteByte(MEM_MRAM, base_addr + i, gAd_data[i]);
	}
}

// Clear wavelog MRAM pointers and flags (called on first boot or delete)
void MEAS_WaveLog_Clear(void)
{
	MEM_WriteWord(MEM_MRAM, M_ADDR_WAVELOG_PTR_CH1, 0);
	MEM_WriteWord(MEM_MRAM, M_ADDR_WAVELOG_PTR_CH2, 0);
	MEM_WriteByte(MEM_MRAM, M_ADDR_WAVELOG_OVF_CH1, 0);
	MEM_WriteByte(MEM_MRAM, M_ADDR_WAVELOG_OVF_CH2, 0);
}

// Save averaged waveform (50 bytes downsampled) + metadata (10 bytes) to MRAM
// Must be called while gAd_data[] still holds the target channel's averaged data
void MEAS_WaveLog_Save(U08 ch)
{
	U16 i;
	U32 base_addr;
	U32 ptr_addr;
	U16 write_idx;
	U32 entry_addr;
	S16 dist_mod;
	S16 start_idx;

	if(ch == APP_CH_1)
	{
		base_addr = M_ADDR_WAVELOG_CH1_START;
		ptr_addr = M_ADDR_WAVELOG_PTR_CH1;
	}
	else
	{
		base_addr = M_ADDR_WAVELOG_CH2_START;
		ptr_addr = M_ADDR_WAVELOG_PTR_CH2;
	}

	// Read current write index from MRAM
	write_idx = MEM_ReadWord(MEM_MRAM, ptr_addr);
	if(write_idx >= WAVELOG_ENTRY_MAX)
		write_idx = 0;

	entry_addr = base_addr + ((U32)write_idx * WAVELOG_ENTRY_SIZE);

	dist_mod = MsANL_GetDistMod(ch);

	// Calculate start index: DistMod - 30 (clamped)
	start_idx = dist_mod - 30;
	if(start_idx < 0) start_idx = 0;
	if(start_idx + 100 > ADC_RAW_SAMPLES) start_idx = ADC_RAW_SAMPLES - 100;

	// Save waveform: downsample 100 -> 50 bytes (every other sample)
	for(i = 0; i < WAVELOG_WAVE_SIZE; i++)
	{
		MEM_WriteByte(MEM_MRAM, entry_addr + i, gAd_data[start_idx + (i * 2)]);

	}

	// Metadata [0-1] DistMod (S16, 2 bytes)
	MEM_WriteWord(MEM_MRAM, entry_addr + 50, (U16)dist_mod);
	// Metadata [2] Gain/AMP - 1st most frequent (U08, 1 byte)
	if(ch == APP_CH_1)
		MEM_WriteByte(MEM_MRAM, entry_addr + 52, MnMSR_GetAmp());
	else
		MEM_WriteByte(MEM_MRAM, entry_addr + 52, lWaveLog_gain_1st);
	// Metadata [3-4] Level (S16, 2 bytes)
	MEM_WriteWord(MEM_MRAM, entry_addr + 53, (U16)MsANL_GetLevelMt(ch));
	// Metadata [5] Threshold percent (U08, 1 byte)
	MEM_WriteByte(MEM_MRAM, entry_addr + 55, (U08)MsANL_GetTrhdPct(ch));
	// Metadata [6] 1st most frequent count (U08)
	// Metadata [7] 2nd most frequent gain (U08)
	// Metadata [8] 2nd most frequent count (U08)
	// Metadata [9] Average gain in 5-min (U08)
	if(ch == APP_CH_1)
	{
		MEM_WriteByte(MEM_MRAM, entry_addr + 56, 0);
		MEM_WriteByte(MEM_MRAM, entry_addr + 57, 0);
		MEM_WriteByte(MEM_MRAM, entry_addr + 58, 0);
		MEM_WriteByte(MEM_MRAM, entry_addr + 59, 0);
	}
	else
	{
		MEM_WriteByte(MEM_MRAM, entry_addr + 56, lWaveLog_gain_1st_cnt);
		MEM_WriteByte(MEM_MRAM, entry_addr + 57, lWaveLog_gain_2nd);
		MEM_WriteByte(MEM_MRAM, entry_addr + 58, lWaveLog_gain_2nd_cnt);
		MEM_WriteByte(MEM_MRAM, entry_addr + 59, lWaveLog_gain_avg);
	}

	// Advance ring buffer
	write_idx++;
	if(write_idx >= WAVELOG_ENTRY_MAX)
	{
		write_idx = 0;
		// Set overflow flag (ring buffer full, wrapping)
		if(ch == APP_CH_1)
			MEM_WriteByte(MEM_MRAM, M_ADDR_WAVELOG_OVF_CH1, 1);
		else
			MEM_WriteByte(MEM_MRAM, M_ADDR_WAVELOG_OVF_CH2, 1);
	}
	MEM_WriteWord(MEM_MRAM, ptr_addr, write_idx);


}


//------------------------------------------------------------------------------------------------------------------------------
//  Auto Gain Functions (Memory Efficient Version)
//------------------------------------------------------------------------------------------------------------------------------
#define AUTO_GAIN_SAMPLE_MAX	220		// Samples per profile
#define AUTO_GAIN_MIN			1		// Minimum gain value
#define AUTO_GAIN_MAX			50		// Maximum gain value
#define AUTO_GAIN_VOLT_THR		85		// Threshold for valid signal (0.8V)
#define AUTO_GAIN_MARGIN_LEFT	20		// Left margin from echo position (cm)
#define AUTO_GAIN_MARGIN_RIGHT	50		// Right margin from echo position (cm)
#define AUTO_GAIN_SMOOTH_SIZE	2		// Smoothing window: +-2 = 5-point average
#define COARSE_STEP				3		// Coarse search step size
#define COARSE_RANGE			9		// Coarse search range +-9
#define FINE_RANGE				2		// Fine search range +-2

// Best profile stored in MRAM (M_ADDR_AUTOGAIN_START ~ M_ADDR_AUTOGAIN_END)
static U08 lAutoGain_MaxSlope;
static U08 lAutoGain_BestGain;
static U16 lAutoGain_RangeMin;			// Dynamic range min (echo_pos - margin_left)
static U16 lAutoGain_RangeMax;			// Dynamic range max (echo_pos + margin_right)
static U08 lAutoGain_MinVolt;			// Min voltage (left side of echo)
static U08 lAutoGain_MaxVolt;			// Max voltage (right side of echo)
static U08 lAutoGain_MinIdx;			// Index of min voltage in lMsr_smooth[]
static U08 lAutoGain_MaxIdx;			// Index of max voltage in lMsr_smooth[]
static U08 lAutoGain_EchoVolt;			// Echo voltage (ADC) at echo position

// Set dynamic range based on echo position (CH1 measurement result)
// Called once before Auto Gain search starts
void MEAS_AutoGain_SetRange(U08 ch)
{
	U16 echo_pos = MsANL_GetDistMod(ch);  // Echo position from CH1
	U16 deadzone = MnMSR_GetDead();
	U16 empty = MnMSR_GetEmpty();
	//U16 empty_range= (MnMSR_GetEmpty*110)/100;

	// Calculate range: echo_pos - left_margin ~ echo_pos + right_margin
	if(echo_pos - AUTO_GAIN_MARGIN_LEFT < deadzone)
		lAutoGain_RangeMin = deadzone;
	else
		lAutoGain_RangeMin = echo_pos - AUTO_GAIN_MARGIN_LEFT;

	if((echo_pos + AUTO_GAIN_MARGIN_RIGHT) > MnMSR_GetEmpty())
		lAutoGain_RangeMax = empty;
	else
		lAutoGain_RangeMax = echo_pos + AUTO_GAIN_MARGIN_RIGHT;

	// Clamp to valid range
	if(lAutoGain_RangeMin < deadzone)
		lAutoGain_RangeMin = deadzone;
	if(lAutoGain_RangeMax > empty)
		lAutoGain_RangeMax = empty;

}

// Copy gAd_data[RangeMin~RangeMax] to lMsr_smooth[0~len]
void MEAS_AutoGain_CopyToSmooth(void)
{
	U16 i;
	U16 len = lAutoGain_RangeMax - lAutoGain_RangeMin;

	if(len > 70) len = 70;

	for(i = 0; i < len; i++)
		lMsr_smooth[i] = gAd_data[lAutoGain_RangeMin + i];
}

// Apply smoothing to lMsr_smooth[] (relative index 0~len)
// Uses smth_cnt (iterations) and smth_rng (radius) from Engineer menu
void MEAS_AutoGain_Smooth(void)
{
	U16 i, j, k;
	U16 sum;
	U08 move;
	U08 num  = MnEGN_GetSmthCnt();
	U08 size = MnEGN_GetSmthRng();
	U08 div  = (size * 2) + 1;
	U16 len  = lAutoGain_RangeMax - lAutoGain_RangeMin;

	if(len > 70) len = 70;

	// Skip if range is too small
	if(len <= div)
		return;

	MEAS_AutoGain_CopyToSmooth();

	for(i = 0; i < num; i++)
	{
		for(j = 0; j < len; j++)
			lMsr_smooth_tmp[j] = lMsr_smooth[j];

		for(j = size; j < len - size; j++)
		{
			sum = lMsr_smooth_tmp[j];
			move = 1;

			for(k = 0; k < size; k++)
			{
				sum += lMsr_smooth_tmp[j + move];
				sum += lMsr_smooth_tmp[j - move];
				move++;
			}

			lMsr_smooth[j] = (U08)(sum / div);
		}
	}
}

// Calculate slope from lMsr_smooth[] (mid_x 중심 좌우 10개)
// Returns: slope value (max_volt - min_volt), or 0 if signal too weak
U08 MEAS_AutoGain_CalcSlope(void)
{
	U16 i;
	U08 min_volt = 255;
	U08 max_volt = 0;
	U16 mid_x = AUTO_GAIN_MARGIN_LEFT;

	// Find min value in left 10 (mid_x-10 ~ mid_x-1)
	for(i = mid_x - 10; i < mid_x; i++)
	{
		if(lMsr_smooth[i] < min_volt)
			min_volt = lMsr_smooth[i];
	}

	// Find max value in right 10 (mid_x ~ mid_x+9)
	for(i = mid_x; i < mid_x + 10; i++)
	{
		if(lMsr_smooth[i] > max_volt)
			max_volt = lMsr_smooth[i];
	}

	// Return slope only if signal is strong enough
	if(max_volt > AUTO_GAIN_VOLT_THR)
	{
		if(max_volt > min_volt)
			return (max_volt - min_volt);
	}

	return 0;
}

// Save current min/max volt and index (call only when best slope found)
void MEAS_AutoGain_SaveBestDetail(void)
{
	U16 i;
	U08 min_volt = 255;
	U08 max_volt = 0;
	U16 mid_x = AUTO_GAIN_MARGIN_LEFT;

	for(i = mid_x - 10; i < mid_x; i++)
	{
		if(lMsr_smooth[i] < min_volt)
		{
			min_volt = lMsr_smooth[i];
			lAutoGain_MinIdx = i;
		}
	}

	for(i = mid_x; i < mid_x + 10; i++)
	{
		if(lMsr_smooth[i] > max_volt)
		{
			max_volt = lMsr_smooth[i];
			lAutoGain_MaxIdx = i;
		}
	}

	lAutoGain_MinVolt = min_volt;
	lAutoGain_MaxVolt = max_volt;
	lAutoGain_EchoVolt = lMsr_smooth[mid_x];
}

// Get calculated auto gain value
U08 MEAS_AutoGain_GetValue(void)
{
	return lMsr.auto_gain;
}

// Get max slope value
U08 MEAS_AutoGain_GetMaxSlope(void)
{
	return lAutoGain_MaxSlope;
}

// Get min/max voltage (raw ADC 0~255, caller converts: val * 240 / 255)
U08 MEAS_AutoGain_GetMinVolt(void)	{	return lAutoGain_MinVolt;	}
U08 MEAS_AutoGain_GetMaxVolt(void)	{	return lAutoGain_MaxVolt;	}
U16 MEAS_AutoGain_GetMinIdx(void)	{	return lAutoGain_RangeMin + lAutoGain_MinIdx;	}
U16 MEAS_AutoGain_GetMaxIdx(void)	{	return lAutoGain_RangeMin + lAutoGain_MaxIdx;	}
// Get echo position and voltage of best waveform
U16 MEAS_AutoGain_GetEchoPos(void)	{	return lAutoGain_RangeMin + AUTO_GAIN_MARGIN_LEFT;	}
U08 MEAS_AutoGain_GetEchoVolt(void)	{	return lAutoGain_EchoVolt;	}
// CH1 analysis getters (raw ADC 0~255, caller converts: val * 240 / 255)
U08 MEAS_Ch1_GetSlope(void)		{	return lCh1_Slope;		}
U08 MEAS_Ch1_GetMinVolt(void)	{	return lCh1_MinVolt;	}
U08 MEAS_Ch1_GetMaxVolt(void)	{	return lCh1_MaxVolt;	}
U08 MEAS_Ch1_GetEchoVolt(void)	{	return lCh1_EchoVolt;	}
U16 MEAS_Ch1_GetMinIdx(void)	{	return lCh1_MinIdx;		}
U16 MEAS_Ch1_GetMaxIdx(void)	{	return lCh1_MaxIdx;		}

// Perform one measurement for Auto Gain search (no MRAM save)
void MEAS_AutoGain_DoMeasure(U08 ch)
{
	MsTPR_CalcVal();                // Temperature calculation
	MsrCfg_HwAll();                 // Hardware configuration
	MsANL_ResetTimer(ch);           // Reset timer/flags
	MsrCfg_CalcSos();               // Speed of Sound calculation
	MsrCfg_AdcTiming();             // ADC timing setup
	MsrCfg_ProcTx(MSR_TX_RUN);      // TX + Gain setting (calls MEAS_SetDacTvg)
	MsrCfg_Dly10cm();               // 10cm delay
	ADC_PrcEcho(ch, FALSE);         // ADC capture - no MRAM save
	MsrCfg_EndCapture();
}

// Auto Gain Search: Coarse-Fine 2-phase search for optimal gain
// Phase 1 (Coarse): step=3, +-9 range, ~7 iterations
// Phase 2 (Fine):   step=1, +-2 around best, ~4 iterations
// Total: ~11 iterations (reduced from 21)
void MEAS_AutoGain_Search(U08 ch)
{
	U08 base_gain = MnMSR_GetAmp();
	U08 fine_base;
	U08 test_gain;
	U08 current_slope;
	U08 i;
	S16 offset, result;

	// Initialize search
	lAutoGain_MaxSlope = 0;
	lAutoGain_BestGain = base_gain;
	lMsr.fauto_gain = 1;

	//======================================
	// Phase 1: Coarse (step=3, +-9, ~7 iterations)
	//======================================
	for(i = 0; i <= (COARSE_RANGE / COARSE_STEP) * 2; i++)
	{
		offset = ((i + 1) / 2) * COARSE_STEP * (1 - 2 * (i & 1));
		result = (S16)base_gain + offset;

		if(result > AUTO_GAIN_MAX || result < AUTO_GAIN_MIN)
			continue;

		test_gain = (U08)result;
		lMsr.auto_calib = test_gain;

		MEAS_AutoGain_DoMeasure(ch);

		// First measurement (i=0): Set dynamic range
		if(i == 0)
		{
			if(ch == APP_CH_2)
				MEAS_AutoGain_SetRange(ch);
		}

		MEAS_AutoGain_Smooth();
		current_slope = MEAS_AutoGain_CalcSlope();

		// i==0: always save to ensure MRAM has valid data
		if(i == 0 || current_slope > lAutoGain_MaxSlope)
		{
			lAutoGain_MaxSlope = current_slope;
			lAutoGain_BestGain = test_gain;
			MEAS_AutoGain_SaveBestDetail();
			ADC_CopyToMRAM(ch);
		}

		DLY_RunMsec(30);
		MDB_PrcMain();
	}

	//======================================
	// Phase 2: Fine (step=1, best +-2, ~4 iterations)
	//======================================
	fine_base = lAutoGain_BestGain;

	for(i = 1; i <= FINE_RANGE * 2; i++)
	{
		offset = ((i + 1) / 2) * (1 - 2 * (i & 1));
		result = (S16)fine_base + offset;

		if(result > AUTO_GAIN_MAX || result < AUTO_GAIN_MIN)
			continue;

		test_gain = (U08)result;
		lMsr.auto_calib = test_gain;

		MEAS_AutoGain_DoMeasure(ch);
		MEAS_AutoGain_Smooth();
		current_slope = MEAS_AutoGain_CalcSlope();

		if(current_slope > lAutoGain_MaxSlope)
		{
			lAutoGain_MaxSlope = current_slope;
			lAutoGain_BestGain = test_gain;
			MEAS_AutoGain_SaveBestDetail();
			ADC_CopyToMRAM(ch);
		}

		DLY_RunMsec(30);
		MDB_PrcMain();
	}

	// Store result
	lMsr.auto_gain = lAutoGain_BestGain;
	lMsr.fauto_gain = 0;
}

//------------------------------------------------------------------------------------------------------------------------------
//  EOF
//------------------------------------------------------------------------------------------------------------------------------

