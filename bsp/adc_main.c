//--------------------------------------------------------------------------------------------------
//  Copyright (C) 2020, WESS-Global Inc., All Rights Reserved.
//
//  The information contained herein is confidential property of WESS-Global Inc. The use,
//  copying, transfer or disclosure of such information is prohibited except by express written
//  agreement with WESS-Global Co.,LTD
//
//  $Date: 2020-07-13 12:00:00 +0900 $
//  $Author: eddie $
//  $Rev: 1.0 $
//--------------------------------------------------------------------------------------------------


//--------------------------------------------------------------------------------------------------
//  Includes
//--------------------------------------------------------------------------------------------------
// chipset
#include "compiler_defs.h"
#include "C8051F120_defs.h"
// sys
#include "sys_def.h"
// self
#include "adc_main.h"
// bsp
#include "bsp_main.h"
#include "mem_main.h"
#include "flash_main.h"
#include "gpio_main.h"
// app
#include "app_main.h"
#include "measure_main.h"
#include "measure_analyze.h"
// menu
#include "menu_engineer.h"
#include "menu_measure.h"

#include "modbus_main.h"

//--------------------------------------------------------------------------------------------------
//  Global variables
//--------------------------------------------------------------------------------------------------
U08 gAd_data[ADC_DATA_MAX];     // CH1: XDATA, CH2: MRAM


//--------------------------------------------------------------------------------------------------
//  Local variables
//--------------------------------------------------------------------------------------------------


//--------------------------------------------------------------------------------------------------
//  Global APIs - MRAM Access Functions (All channels use MRAM)
//--------------------------------------------------------------------------------------------------
// Get max ADC index based on Empty setting (Empty * 1.10)
// Returns minimum of (Empty * 1.10) or ADC_DATA_MAX
U16 ADC_GetMaxIdx(void)
{
	U16 empty = MnMSR_GetEmpty();
	U16 max_idx = (U16)(empty * 1.10);

	if(max_idx > ADC_RAW_SAMPLES)
		max_idx = ADC_RAW_SAMPLES;
	if(max_idx < 100)  // Minimum safety limit
		max_idx = 100;

	return max_idx;
}

// Get MRAM base address for channel (CH2 only - AutoGain Search용)
U32 ADC_GetMramAddr(U08 ch)
{
	return M_ADDR_CH2_ADC_START;
}

// Get ADC data (direct XDATA access - fast)
U08 ADC_GetData(U08 ch, U16 idx)
{
	return gAd_data[idx];  // XDATA 직접 접근 (~100ns)
}

// Set ADC data (direct XDATA access - fast)
void ADC_SetData(U08 ch, U16 idx, U08 val)
{
	gAd_data[idx] = val;  // XDATA 직접 접근 (~100ns)
}

// Copy gAd_data to MRAM (for specified channel)
// Uses Empty * 1.10 as max index for speed optimization
void ADC_CopyToMRAM(U08 ch)
{
	U16 i;
	U16 max_idx = ADC_GetMaxIdx();
	U32 addr = ADC_GetMramAddr(ch);
	for(i=0; i<max_idx; i++)
	{
		MEM_WriteByte(MEM_MRAM, addr + i, gAd_data[i]);

	}
}

// Load from MRAM to gAd_data (for specified channel)
// Uses Empty * 1.10 as max index for speed optimization
void ADC_LoadFromMRAM(U08 ch)
{
	U16 i;
	U16 max_idx = ADC_GetMaxIdx();
	U32 addr = ADC_GetMramAddr(ch);
	for(i=0; i<max_idx; i++)
	{
		gAd_data[i] = MEM_ReadByte(MEM_MRAM, addr + i);
	}
}


//--------------------------------------------------------------------------------------------------
//  Global APIs
//--------------------------------------------------------------------------------------------------
// OLD: void Init_ADC0(void)
void AD0_InitBoot(void)
{
	SFRPAGE = ADC0_PAGE;
	ADC0CN  = 0x80;
}

void ADC_InitVari(void)
{
	U16 i;

	for(i=0; i<ADC_DATA_MAX; i++)
	    gAd_data[i] = 0;
}

// OLD: unsigned int ADC0_convert(unsigned char Sel_ch_UC_L)
U16 AD0_GetRegs(U08 idx)
{
    U16 rtn = 0;
    U08 old;

    old = SFRPAGE;

    SFRPAGE = ADC0_PAGE;

    AD0EN   = 0;
    ADC0CF  = 0xF8;
    ADC0CN  = 0xC0;  	// 0x80;
    AMX0SL  = idx;		// select AIN_chanel
    AD0INT  = 0;		// Clear pending conversion complete indicator
    AD0BUSY = 1;		// Start ADC conversion
    while (!AD0INT);

    rtn = ADC0H;
    rtn = (rtn << 8) | ADC0L;

    SFRPAGE = old;

    return rtn;
}

// OLD: void AD_raw_data_Write(void)
void ADC_WriteRaw(U08 ch)
{
    U32 i;
	U32 addr;
	U32 base;
    U08 old = SFRPAGE;

	if(ch == APP_CH_1)	base = MEM_ADDR_RAW_CH1;
	else				base = MEM_ADDR_RAW_CH2;

	for(i=0; i<ADC_RAW_SAMPLES; i++)
	{
		//MDB_PrcMain();

		addr = (base-1) + (i*MnEGN_GetAdcNumb()) + MsANL_GetCtEcho(ch);

		MEM_WriteByte(MEM_MRAM, addr, ADC_GetData(ch, i));

	}

    SFRPAGE = old;
	//MDB_PrcMain();
}

void ADC_AvrgRaw(U08 ch, U08 sel)
{
    U08 i, avg;
    U16 dummy, sum, j;
    U08 old = SFRPAGE;
	U32 base;
	U08 cur_echo;

	if(ch == APP_CH_1)	base = MEM_ADDR_RAW_CH1;
	else				base = MEM_ADDR_RAW_CH2;

	if(!MEAS_GetFgAdc(ch))		avg = MsANL_GetCtEcho(ch);
	else
	{
		if(sel ==TRUE)
			avg = MEAS_GetCtAvrg()-1;
		else
			avg = MEAS_GetCtAvrg();
	}

	cur_echo = MsANL_GetCtEcho(ch);
	if(avg > cur_echo)	avg = cur_echo;
	if(avg == 0)		avg = 1;

    MEM_ReadSeq_StartAddr(MEM_MRAM, base);

    for(j=0; j<ADC_RAW_SAMPLES; j++)
    {
		//MDB_PrcMain();

        sum = 0;

        for(i=0; i<avg; i++)
            sum += MEM_ReadSeq_ByteData(MEM_MRAM);

		//MDB_PrcMain();
        for (i=0; i<(MnEGN_GetAdcNumb()-avg); i++)
            dummy += MEM_ReadSeq_ByteData(MEM_MRAM);

        ADC_SetData(ch, j, sum / avg);

    }
    MEM_RwSeq_End(MEM_MRAM);

    SFRPAGE = old;
	//MDB_PrcMain();
}

void ADC_ProcSmooth(U08 ch, U16 num, U16 size)
{
    U16 sum;
    U16 i, j, k;
    U08 move, cnt;

    cnt = 3;

    for(i=0; i<num; i++)
    {
        cnt = 3;
        for(j=1; j<size; j++)
        {
        //MDB_PrcMain();
        	move = 1;

        	for (k=0; k<j; k++)
        	{
        		sum += ADC_GetData(ch, j+move);
        		sum += ADC_GetData(ch, j-move);
        		move++;
        	}

        	sum += ADC_GetData(ch, j);
        	ADC_SetData(ch, j, (U08)(sum / cnt));
        	cnt += 2;
        	sum = 0;
        }

        for(j= size; j<ADC_RAW_SAMPLES-size; j++)
        {
        	move = 1;

        	for (k = 0; k < size; k++)
        	{
        		sum += ADC_GetData(ch, j+move);
        		sum += ADC_GetData(ch, j-move);
        		move++;
        	}

        	sum += ADC_GetData(ch, j);
        	ADC_SetData(ch, j, (U08)(sum / ((size * 2) + 1)));
        	sum = 0;
        }

        cnt = (size * 2) - 1;

        for(j=ADC_RAW_SAMPLES-size; j<ADC_RAW_SAMPLES; j++)
        {
        	move = 1;

        	for(k=size; k>1; k--)
        	{
        		sum += ADC_GetData(ch, j+move);
        		sum += ADC_GetData(ch, j-move);
        		move++;
        	}
        	sum += ADC_GetData(ch, j);

        	if(cnt == 0)    ADC_SetData(ch, j, 0);
        	else            ADC_SetData(ch, j, (U08)(sum / cnt));

        	cnt -= 2;
        	size--;
        	sum = 0;
        }
    }
}

// OLD: void ADC_Echo(void)
// save_mram: TRUE=MRAM에 저장, FALSE=XDATA만 사용 (Auto Gain 검색용)
// Uses Empty * 1.10 as max index for speed optimization
void ADC_PrcEcho(U08 ch, U08 save_mram)
{
	U16 i;
	U16 max_idx = ADC_GetMaxIdx();
	U08 old = SFRPAGE;

	SFRPAGE = CONFIG_PAGE;
	SBIT_P6_B6 = 1;

	SFRPAGE = ADC0_PAGE;        //ADC0_PAGE 0x00, TMR2_PAGE 0x00, LEGACY_PAGE 0x00
	AD0INT  = 0;
	SFRPAGE = TMR2_PAGE;
	TR2 = 1;

	// ADC capture to gAd_data (Empty * 1.10 samples)
	for(i=10; i<max_idx; i++)
	{
		SFRPAGE = ADC0_PAGE;
		while(!AD0INT);

		TF2 = 0;
		AD0INT = 0;

		gAd_data[i] = ADC0H;

		SFRPAGE = CONFIG_PAGE;
		SBIT_P6_B6 = ~SBIT_P6_B6;
	}

	SFRPAGE = TMR2_PAGE;
	TR2 = 0;
	TF2 = 0;

	SFRPAGE = old;

#if 0
		// Copy to MRAM only if save_mram is TRUE
		if(save_mram)
			ADC_CopyToMRAM(ch);
#endif


	
}



// EOF

