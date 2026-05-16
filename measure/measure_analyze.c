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
// lib
#include "compiler_defs.h"
#include "C8051F120_defs.h"
// sys
#include "sys_def.h"
// self
#include "measure_analyze.h"
// bsp
#include "bsp_main.h"
#include "dly_main.h"
#include "flash_main.h"
#include "gpio_main.h"
#include "tmr_main.h"
#include "mem_main.h"
#include "btn_main.h"
#include "adc_main.h"
#include "lcd_main.h"
#include "lcd_data.h"
// app
#include "font_def.h"
#include "app_main.h"
#include "isr_main.h"
// disp
#include "disp_main.h"
#include "disp_menu.h"
#include "disp_string.h"
// msr
#include "measure_main.h"
// menu
#include "menu_box.h"
#include "menu_system.h"
#include "menu_measure.h"
#include "menu_output.h"
#include "menu_engineer.h"

#include "modbus_main.h"
//------------------------------------------------------------------------------------------------------------------------------
//  Global variables
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Local variables
//------------------------------------------------------------------------------------------------------------------------------
LS_MsANL lMsAnl;


//------------------------------------------------------------------------------------------------------------------------------
//  Local Funtions
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Access Local Variables
//------------------------------------------------------------------------------------------------------------------------------
// Get Flag
U08 MsANL_GetFgEcoChk(U08 ch)		{	return lMsAnl.fEco_chk[ch];		}
U08 MsANL_GetFgEcoDly(U08 ch)		{	return lMsAnl.fEco_dly[ch];		}
U08 MsANL_GetFgTimWin(U08 ch)		{	return lMsAnl.fTim_win[ch];		}
U08 MsANL_GetFgEcoDtt(U08 ch)		{	return lMsAnl.fEco_dtt[ch];		}
U08 MsANL_GetFgEcoTrk(U08 ch)		{	return lMsAnl.fEco_trk[ch];		}
U08 MsANL_GetFgErr(U08 ch)			{	return lMsAnl.fErr[ch];			}
// Get Counter
U08 MsANL_GetCtEcho(U08 ch)			{	return lMsAnl.cEcho[ch];		}
// Get Value
S16 MsANL_GetLevelMt(U08 ch)		{	return lMsAnl.level_mt[ch];		}
S16 MsANL_GetLevelFt(U08 ch)		{	return lMsAnl.level_ft[ch];		}
S16 MsANL_GetDistaMt(U08 ch)		{	return lMsAnl.dista_mt[ch];		}
S16 MsANL_GetDistaFt(U08 ch)		{	return lMsAnl.dista_ft[ch];		}
U16 MsANL_GetDampNum(U08 ch)		{	return lMsAnl.damp_num[ch];		}
S16 MsANL_GetDist1st(U08 ch)		{	return lMsAnl.dist_1st[ch];		}
S16 MsANL_GetDistMod(U08 ch)		{	return lMsAnl.dist_mod[ch];		}
U16 MsANL_GetEmpty(void)			{	return lMsAnl.empty;			}
U16 MsANL_GetTrhdPct(U08 ch)		{	return lMsAnl.trhd_pct[ch];		}
U08 MsANL_GetErrStat(U08 ch)		{	return lMsAnl.err_stat[ch];		}
// Set Flag
void MsANL_SetFgTimWin(U08 ch, U08 flg)		{	lMsAnl.fTim_win[ch] = flg;		}
// Set Counter
void MsANL_SetCtEcho(U08 ch, U08 cnt)		{	lMsAnl.cEcho[ch] = cnt;			}
// Set Value
void MsANL_SetDistaMt(U08 ch, S16 val)		{	lMsAnl.dista_mt[ch] = val;		}
void MsANL_SetDistMod(U08 ch, S16 val)		{	lMsAnl.dist_mod[ch] = val;		}


//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Public
//------------------------------------------------------------------------------------------------------------------------------
void MsANL_ResetFlag(U08 ch)
{
	lMsAnl.fMty_ovr[ch] = FALSE;
	lMsAnl.fTim_win[ch] = FALSE;

	lMsAnl.cEco_wt[ch] = 0;
	lMsAnl.cErr_tw[ch] = 0;
	lMsAnl.cErr_eco[ch] = 0;
	lMsAnl.cEcho[ch] = 1;

	lMsAnl.damp_num[ch] = 0;
}

void MsANL_ResetTimer(U08 ch)
{
	int i;

	for(i=0; i<10; i++)     //DZ_min_UC_G = 10;
	    ADC_SetData(ch, i, 0);

	lMsAnl.fEco_dtt[ch] = FALSE;
	lMsAnl.fEco_trk[ch] = 0;
	lMsAnl.fEco_chk[ch] = 0;

	SFRPAGE = PCA0_PAGE;
	PCA0H = 0;
	PCA0L = 0;              //PCA0CN = 0x00;	//CR = 0;
	SFRPAGE = TMR2_PAGE;
	TF2 = 0;                //TMR2H = 0; TMR2L = 0;
}

void MsANL_InitVari(void)
{
	U08 ch;

	for(ch = 0; ch < APP_CH_MAX; ch++)
	{
		// flag
		lMsAnl.fMty_ovr[ch] = FALSE;
		lMsAnl.fTim_win[ch] = FALSE;
		lMsAnl.fEco_dly[ch] = FALSE;
		lMsAnl.fEco_chk[ch] = FALSE;
		lMsAnl.fEco_dtt[ch] = FALSE;
		lMsAnl.fEco_trk[ch] = FALSE;
		lMsAnl.fErr[ch]     = FALSE;
		// counter
		lMsAnl.cEco_wt[ch] = 0;
		lMsAnl.cErr_tw[ch] = 0;
		lMsAnl.cErr_eco[ch] = 0;
		lMsAnl.cEcho[ch] = 1;
		// value
		lMsAnl.level_mt[ch] = 0;
		lMsAnl.level_ft[ch] = 0;
		lMsAnl.dista_mt[ch] = 0;
		lMsAnl.dista_ft[ch] = 0;
		lMsAnl.dist_1st[ch] = 0;
		lMsAnl.dist_mod[ch] = 0;
		lMsAnl.trhd_pct[ch] = 127;
		lMsAnl.damp_num[ch] = 0;
		lMsAnl.err_stat[ch] = MsANL_ERR_NONE;
		lMsr.fAdc_full[ch] = 0;

	}

	lMsr.cIntv = 0;
}

void ANZ_SetEmptyPct(U08 pct)     // OLD: void Set_Empty_110_percent(void)
{
	lMsAnl.empty = (MnMSR_GetEmpty() * (pct/10)) / 10;
}

// OLD: void TW_Set(void)
void ANZ_SetTw(U08 ch)	// Time Window
{
	U08 i;
	U32 max_idx = 0;
	U32 max_wdt = 0;
	U16 max_val = 0;
	U32 tmp_wdt = 0;
	U16 signal  = MEM_ReadWord(MEM_MRAM, M_ADDR_ECHO_START);
	U08 tw_rng  = MnMSR_GetTwRng();

	if(signal == 0)
		return;

	if(!MnEGN_GetFgTwMod())
	{	// First Echo TW Mode
		if((signal + tw_rng) < lMsAnl.empty)		lMsAnl.tm_wd_hi[ch] = signal + tw_rng;
		else											lMsAnl.tm_wd_hi[ch] = lMsAnl.empty;

		if(signal > tw_rng)			lMsAnl.tm_wd_lo[ch] = signal - tw_rng;
		else						lMsAnl.tm_wd_lo[ch] = signal;

		lMsAnl.dist_mod[ch] = signal;
	}
	else
	{	// Maximum Echo TW Mode
		for(i=0; i<32; i+=2)
		{
			tmp_wdt = MEM_ReadWord(MEM_MRAM, M_ADDR_ECHO_END + i);

			if (tmp_wdt > max_wdt)
			{
				max_wdt = tmp_wdt;
				max_idx = M_ADDR_ECHO_START + i;
			}
		}

		max_val = MEM_ReadWord(MEM_MRAM, max_idx);

		// TW High Level Set
		if((max_val + tw_rng) < lMsAnl.empty)		lMsAnl.tm_wd_hi[ch] = max_val + tw_rng;
		else											lMsAnl.tm_wd_hi[ch] = lMsAnl.empty;
		// TW Low Level Set
		if(max_val > tw_rng)		lMsAnl.tm_wd_lo[ch] = max_val - tw_rng;
		else						lMsAnl.tm_wd_lo[ch] = max_val;

		lMsAnl.dist_mod[ch] = max_val;
	}

	lMsAnl.fTim_win[ch] = TRUE;
	lMsAnl.fEco_trk[ch] = TRUE;
}

void MsANL_Proc1Sec(void)
{
	U08 ch;

	for(ch = 0; ch < APP_CH_MAX; ch++)
	{
		if(lMsAnl.fEco_dly[ch])
		{
			if(++lMsAnl.cEco_wt[ch] < 30)
				continue;
		}
		else
		{
			lMsAnl.cEco_wt[ch] = 0;
			continue;
		}

		lMsAnl.cEco_wt[ch] = 0;
		lMsAnl.fEco_dly[ch] = FALSE;
		lMsAnl.cErr_eco[ch] = 0;
	}
}

void MsANL_CheckErr(U08 ch)
{
	if(!lMsAnl.fEco_chk[ch])
		lMsAnl.cErr_eco[ch]++;

	if(gDp.f_err_tprt)
	{
		lMsAnl.err_stat[ch] = MsANL_ERR_TPRT;
		lMsAnl.fErr[ch] = TRUE;
		return;
	}

	if(lMsAnl.cErr_eco[ch] > MnOUT_GetEchoDly())
	{
		lMsAnl.err_stat[ch] = MsANL_ERR_ECHO;
		lMsAnl.fErr[ch] = TRUE;
		if(lMsAnl.fEco_chk[ch])
			lMsAnl.fEco_dly[ch] = TRUE;
		return;
	}

	if(lMsAnl.cErr_eco[ch] > (MnMSR_GetIntv()+3))
	{
		if(lMsAnl.fEco_chk[ch])
		{
			lMsAnl.fEco_dly[ch] = TRUE;
			return;
		}
	}

	lMsAnl.err_stat[ch] = MsANL_ERR_NONE;
	lMsAnl.fErr[ch] = FALSE;
}

void ANZ_ChkEcho_Level(U08 ch)
{
    int i;
	#if 1
    for(i=MnMSR_GetDead(); i<lMsAnl.empty; i++)
    {
        if(ADC_GetData(ch, i) > MnEGN_GetTrhdMin())
            lMsAnl.fEco_chk[ch] = TRUE;
    }
	#else
    for(i=MSR_NUM_ECHO_CHK_START; i<lMsAnl.empty; i++)
    {
        if(ADC_GetData(ch, i) > MnEGN_GetTrhdMin())
            lMsAnl.fEco_chk[ch] = TRUE;
    }
	#endif
}

void ANZ_CalcTrshd(U08 ch)      // Threshold
{
	U16 i;
	F32 aux0;
	F32 temp;
	U16 start, end;
	U16 min = 255;
	U16 max = 0;
	U16 range = 0;
	U16 dist = 0;
	U16 calc = 0;
	U32 empty  = MnMSR_GetEmpty();
	U16 dead   = MnMSR_GetDead();
	U08 tw_rng = MnMSR_GetTwRng();
	U08 ftest  = MnMSR_GetFgTest();
	U16 trhd_gab = MnEGN_GetTrhdGab();
	U08 trhd_low = MnEGN_GetTrhdLow();
	U08 th_st_rg = MnEGN_GetThStRng();

	if(lMsAnl.fEco_chk[ch] == TRUE)
		lMsAnl.cEcho[ch]++;

	if(th_st_rg == 0)
		empty = lMsAnl.empty;
	else
	{
		temp  = 1 - (th_st_rg * 0.01);
		empty = MnMSR_GetEmpty() * temp;
	}

	if(!MnEGN_GetFgThMod())
	{
		start = dead;
		end   = lMsAnl.dist_mod[ch] + MnEGN_GetTrhdRng();
	}
	else
	{
        dist = lMsAnl.dist_mod[ch];
        temp = MnMSR_GetEmpty() / 100;
        calc = temp * (U16)MnEGN_GetThTwRng();
        range = tw_rng + calc;
        start = dist - range;
        end   = dist + range;
	}

	if(ftest)
		start = dead;

	if((start < dead) || (start > lMsAnl.empty))
		start = dead;

	if(end > lMsAnl.empty)
		end = lMsAnl.empty;

	if(lMsAnl.fTim_win[ch] && !ftest)
	{
		for(i=start; i<end; i++)
		{
			if(ADC_GetData(ch, i) > max)     max = ADC_GetData(ch, i);
			if(ADC_GetData(ch, i) < min)     min = ADC_GetData(ch, i);
		}
	}
    else
    {
        for(i=dead; i<empty; i++)
        {
        	if(ADC_GetData(ch, i) > max)     max = ADC_GetData(ch, i);
        	if(ADC_GetData(ch, i) < min)     min = ADC_GetData(ch, i);
        }
    }
    aux0 = MnMSR_GetTrhdPer();

	if(MnEGN_GetFgDzMod())
	{
		if((lMsAnl.dist_mod[ch] - dead) < 15)
			min = 22;
	}

	if(min > 229)     // 255*90% = 229.5
	{
		aux0 = (max * aux0) / 100.0;
		lMsAnl.trhd_pct[ch] = aux0;
	}
	else if ((max - min) < trhd_gab)
	{
		if ((255 - min) < trhd_gab)
		{
			aux0 = (max * aux0) / 100.0;
			lMsAnl.trhd_pct[ch] = aux0;
		}
		else
			lMsAnl.trhd_pct[ch] = min + trhd_gab;
	}
	else
	{
		aux0 = ((max - min) * aux0) / 100.0;
		lMsAnl.trhd_pct[ch] = min + aux0;
	}

	if(lMsAnl.trhd_pct[ch] < trhd_low)
		lMsAnl.trhd_pct[ch] = trhd_low;

	if(MnMSR_GetTrhdMod() == MnMSR_TRHD_MOD_AUTO)		lMsAnl.trhd_pct[ch] = lMsAnl.trhd_pct[ch];
	else												lMsAnl.trhd_pct[ch] = MnMSR_GetTrhdFix();
}

static U32 lDampSum[APP_CH_MAX];
U32 MsANL_GetDampSum(U08 ch)		{	return lDampSum[ch];			}

void ANZ_CalcDamp(U08 ch)
{
	U32 i;
	U16 num;
	U32 sum;
	U32 addr_s;
	U32 addr_e;
	U32 addr_n;

	switch(MnMSR_GetDamp())
	{																// 	OLD
		case MnMSR_DAMP_I01_T0001:		num = 1;		break;		//  1 sec	   1
		case MnMSR_DAMP_I02_T0010:		num = 10;		break;		// 30 sec	  30
		case MnMSR_DAMP_I03_T0020:		num = 20;		break;		//  1 min	  60
		case MnMSR_DAMP_I04_T0040:		num = 40;		break;		//  2 min	 120
		case MnMSR_DAMP_I05_T0100:		num = 100;		break;		//  5 min    300
		case MnMSR_DAMP_I06_T0200:		num = 200;		break;		// 10 min    600
		case MnMSR_DAMP_I07_T0600:		num = 600;		break;		// 30 min   1800
		case MnMSR_DAMP_I08_T1200:		num = 1200;		break;		// 60 min   3600
	}

	lMsAnl.damp_num[ch]++;

	if(ch == APP_CH_1)	{ addr_s = M_ADDR_DAMP_CH1_START;	addr_e = M_ADDR_DAMP_CH1_END; }
	else				{ addr_s = M_ADDR_DAMP_CH2_START;	addr_e = M_ADDR_DAMP_CH2_END; }

	for(i=addr_s+2; i<=addr_e; i+=2)
	{
		MEM_WriteWord(MEM_MRAM, i - 2, MEM_ReadWord(MEM_MRAM, i));
		//MDB_PrcMain();
	}
	//MDB_PrcMain();
	MEM_WriteWord(MEM_MRAM, addr_e, lMsAnl.dist_mod[ch]);

	//MDB_PrcMain();

	if(lMsAnl.damp_num[ch] >= num)
	{
		lMsAnl.damp_num[ch] = num;
		sum = 0;

		for(i=(addr_e - ((num - 1) * 2)); i<=addr_e; i += 2)
		{
			sum += MEM_ReadWord(MEM_MRAM, i);
			//MDB_PrcMain();
		}
		lMsAnl.dista_mt[ch] = sum / lMsAnl.damp_num[ch];
		lDampSum[ch] = sum;
	}
	else
	{
		addr_n = addr_e;
		sum = 0;

		for(i=0; i<lMsAnl.damp_num[ch]; i++)
		{
			sum += MEM_ReadWord(MEM_MRAM, addr_n);
			addr_n -= 2;
			//MDB_PrcMain();
		}

		lMsAnl.dista_mt[ch] = sum / lMsAnl.damp_num[ch];
		lDampSum[ch] = sum;
	}
}

void MsANL_CalcLevel(U08 ch)
{
	F32 feet = 0;
	U16 empty  = MnMSR_GetEmpty();
	U16 dead   = MnMSR_GetDead();
	S16 offset = MnMSR_GetOffs();

	if(MnMSR_GetOper() == MnMSR_OPER_LEVEL)		lMsAnl.dista_mt[ch] -= offset;
	else										lMsAnl.dista_mt[ch] += offset;

	if(lMsAnl.dista_mt[ch] < dead)
		lMsAnl.dista_mt[ch] = dead;

	if(lMsAnl.dista_mt[ch] > empty)
	{
		lMsAnl.fMty_ovr[ch] = TRUE;
		lMsAnl.dista_mt[ch] = empty;
	}
	else
		lMsAnl.fMty_ovr[ch] = FALSE;

	lMsAnl.level_mt[ch] = empty - lMsAnl.dista_mt[ch];

	if(MnMSR_GetUnit() == MnMSR_UNIT_FEET)
	{
		feet = (lMsAnl.dista_mt[ch] * MSR_CALC_M2F_CONST) + 0.5;
		lMsAnl.dista_ft[ch] = feet;

		feet = (lMsAnl.level_mt[ch] * MSR_CALC_M2F_CONST) + 0.5;
		lMsAnl.level_ft[ch] = feet;
	}
}

void MsANL_TrackingSignal(U08 ch)
{
	U16 i;
	U16 tmp1;			// OLD: unsigned int dummy_1_UI_L;
	U32 addr_stt = M_ADDR_ECHO_START;
	U08 tw_rng = MnMSR_GetTwRng();

	for(i=0; i<MsANL_SIG_NUM; i++)
	{
		tmp1 = i * 2;
		if((MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) < lMsAnl.tm_wd_hi[ch]) &&
		   (MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) > lMsAnl.tm_wd_lo[ch]))
		{
			lMsAnl.dist_mod[ch] = MEM_ReadWord(MEM_MRAM, addr_stt + tmp1);

			if ((MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) + tw_rng) < (lMsAnl.empty))
				lMsAnl.tm_wd_hi[ch] = MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) + tw_rng;
			else
				lMsAnl.tm_wd_hi[ch] = lMsAnl.empty;

			if (MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) > tw_rng)
				lMsAnl.tm_wd_lo[ch] = MEM_ReadWord(MEM_MRAM, addr_stt + tmp1) - tw_rng;
			else
				lMsAnl.tm_wd_lo[ch] = 10;

			i = MsANL_SIG_NUM;
			lMsAnl.fEco_trk[ch] = TRUE;
		}
	}
	//MDB_PrcMain();

	if	(lMsAnl.fEco_trk[ch])	lMsAnl.cErr_tw[ch] = 0;
	else						lMsAnl.cErr_tw[ch]++;

	if(lMsAnl.cErr_tw[ch] > MnMSR_GetTwDly())
	{
		lMsAnl.fTim_win[ch] = FALSE;
		lMsAnl.cErr_tw[ch]  = 0;
		lMsAnl.damp_num[ch] = 0;

		MEAS_ResetFlag(ch);
	}
}

void MsANL_ProcSignal(U08 ch)
{
	U16 i;
	U32 num = 0;		// OLD: unsigned long Cnt_Sig_num_UL_L;
	U32 cnt = 0;
	U16 w_sig = 0;		// OLD: unsigned int Width_sig_UI_L;
	U08 f_lvl = 0;		// OLD: unsigned char Flag_level_condition_UC_L;
	U32 c_width = 0;	// OLD: unsigned long Cnt_Index_width_UL_L;
	U32 stt = M_ADDR_ECHO_START;
	U32 end = M_ADDR_ECHO_END;
	F32 veloc = MEAS_GetVeloc();

	// Analysis Frequency
	MEM_Reset_Status();

	for(i=0; i<MsANL_SIG_NUM; i++)
	{
		//MDB_PrcMain();
		MEM_WriteWord(MEM_MRAM, stt+cnt, 0);
		MEM_WriteWord(MEM_MRAM, end+cnt, 0);
		cnt += 2;
	}

	for(i=MnMSR_GetDead(); i<ADC_GetMaxIdx(); i++)		// Threshold over Index, Width save (Empty * 1.10)
	{
		//MDB_PrcMain();
		if(f_lvl == FALSE)
		{
			if(ADC_GetData(ch, i) > lMsAnl.trhd_pct[ch])
			{
				f_lvl = TRUE;
				MEM_WriteWord(MEM_MRAM, stt+num, i);

				c_width++;
			}
		}
		else
		{
			if(ADC_GetData(ch, i) > lMsAnl.trhd_pct[ch])
				c_width++;
			else
			{
				w_sig = ((c_width * 2 * 10000) / veloc);

				if(w_sig > (MnMSR_GetAsf() + 20))
				{
					MEM_WriteWord(MEM_MRAM, end + num, w_sig);
					num += 2;
				}
				else
					MEM_WriteWord(MEM_MRAM, stt + num, 0);

				f_lvl = FALSE;
				c_width = 0;

				if(num > (MsANL_SIG_NUM - 1) * 2)
				{
					i   = ADC_DATA_MAX;
					num = (MsANL_SIG_NUM - 1) * 2;
				}
			}
		}

		if(f_lvl == FALSE && i > lMsAnl.empty)
			i = ADC_DATA_MAX;
	}
	//MDB_PrcMain();

	if(f_lvl == TRUE)
	{
		w_sig = ((c_width * 2 * 10000) / veloc);

		if(w_sig > (MnMSR_GetAsf() + 20))		MEM_WriteWord(MEM_MRAM, end+num, w_sig);
		else									MEM_WriteWord(MEM_MRAM, stt+num, 0);
	}

	lMsAnl.dist_1st[ch] = MEM_ReadWord(MEM_MRAM, stt);

	if(MEM_ReadWord(MEM_MRAM, stt) != 0)
		lMsAnl.fEco_dtt[ch] = TRUE;
}


//------------------------------------------------------------------------------------------------------------------------------
//  EOF
//------------------------------------------------------------------------------------------------------------------------------

