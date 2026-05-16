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
// std
#include <math.h>
#include <intrins.h>
#include <stdarg.h>
#include <string.h>
// chipset
#include "compiler_defs.h"
#include "C8051F120_defs.h"
// sys
#include "sys_def.h"
// self
#include "menu_test.h"
// bsp
#include "flash_main.h"
#include "gpio_main.h"
#include "tmr_main.h"
#include "dly_main.h"
#include "adc_main.h"
#include "btn_main.h"
#include "lcd_main.h"
#include "lcd_data.h"
// app
#include "isr_main.h"
#include "app_main.h"
#include "prtc_main.h"
#include "uart_main.h"
#include "font_def.h"
#include "measure_main.h"
#include "measure_analyze.h"
// disp
#include "disp_main.h"
#include "disp_menu.h"
#include "disp_string.h"
// bsp (MRAM)
#include "mem_main.h"
// menu
#include "menu_box.h"
#include "menu_main.h"
#include "menu_system.h"
#include "menu_measure.h"
#include "menu_output.h"


//------------------------------------------------------------------------------------------------------------------------------
//  Global variables
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Local variables
//------------------------------------------------------------------------------------------------------------------------------
LS_MnTST lMnTst;


//------------------------------------------------------------------------------------------------------------------------------
//  Local Funtions
//------------------------------------------------------------------------------------------------------------------------------
void MnTst_Global_Cnt(void)
{
	MnBOX_DispBox();
	MnBOX_DispStr(MnSYS_LANG_ENG, MnBOX_X06, MnBOX_Y01, F_F, "AutoGain");

	lMnTst.Gloval_fCnt = MnBOX_SelArg4(MnSYS_LANG_ENG, lMnTst.Gloval_fCnt, MnBOX_X11, "NO", MnBOX_X10, "YES", 0, "", 0, "", 2);

}

#define ECHO_AMP_TX_SIZE	600

void MnTst_EchoAmp_TxWave(void)
{
	U16 i;
	U08 old = SFRPAGE;

	SFRPAGE = CONFIG_PAGE;
	SBIT_RS485_TR = PRT_485_TX_ON;
	DLY_RunMsec(1);

	SFRPAGE = UART0_PAGE;

	UT0_TxByte(0x30);	// Header
	UT0_TxByte(0x30);
	UT0_TxByte(0x30);
	UT0_TxByte(0x30);

	for(i = 0; i < ECHO_AMP_TX_SIZE; i++)
		UT0_TxByte(gAd_data[i]);

	SFRPAGE = CONFIG_PAGE;
	SBIT_RS485_TR = PRT_485_RX_ON;

	SFRPAGE = old;
}

#if 0

void MnTst_EchoAmp_Test(void)
{
	U08 pStr[APP_STR_LENGTH] = {0, };

	lMnTst.EchoAmp_Cnt = 1;

	SFRPAGE = CONFIG_PAGE;

	MEAS_SetAutoGain(1, lMnTst.EchoAmp_Cnt);
	MEAS_CfgSens(4);
	MEAS_PrcEcho(APP_CH_1);

	LDT_ClrBuff(LCD_X_START, LCD_Y_START, LCD_X_END, LCD_Y_END);

	DpSTR_DrawLin(FT_EN_08x16, FALSE, 5, 0, "AMP:");
	APP_Num2Str(lMnTst.EchoAmp_Cnt, pStr, 2, 0, FALSE);
	DpSTR_DrawLin(FT_EN_08x16, FALSE, 40, 0, pStr);

	DSP_DrawEchoQ(gAd_data);
	LDT_UpdBuff(LCD_Y_START, LCD_Y_END);

	TMR3_Start1sec();
	gIsr_tm3_cnt = 0;

	do
	{
		if(gIsr_tm3_cnt >= 100)
		{
			gIsr_tm3_cnt = 0;

			MEAS_SetAutoGain(1, lMnTst.EchoAmp_Cnt);
			MEAS_CfgSens(4);
			MEAS_PrcEcho(APP_CH_1);

			MnTst_EchoAmp_TxWave();

			DpSTR_DrawLin(FT_EN_08x16, FALSE, 5, 0, "AMP:");
			APP_Num2Str(lMnTst.EchoAmp_Cnt, pStr, 2, 0, FALSE);
			DpSTR_DrawLin(FT_EN_08x16, FALSE, 40, 0, pStr);

			DSP_DrawEchoQ(gAd_data);
			LDT_UpdBuff(LCD_Y_START, LCD_Y_END);

			if(++lMnTst.EchoAmp_Cnt > 50)
				lMnTst.EchoAmp_Cnt = 1;
		}
	}
	while(_SBIT_BTN_EXIT);

	MEAS_SetAutoGain(0, 0);
	TMR3_Stop1sec();
}

#endif
// Get wavelog recorded count for channel
U16 MnTst_WaveLog_GetCount(U08 ch)
{
	U32 ptr_addr, ovf_addr;
	U16 write_idx;
	U08 overflow;

	if(ch == APP_CH_1)
	{
		ptr_addr = M_ADDR_WAVELOG_PTR_CH1;
		ovf_addr = M_ADDR_WAVELOG_OVF_CH1;
	}
	else
	{
		ptr_addr = M_ADDR_WAVELOG_PTR_CH2;
		ovf_addr = M_ADDR_WAVELOG_OVF_CH2;
	}

	write_idx = MEM_ReadWord(MEM_MRAM, ptr_addr);
	overflow = MEM_ReadByte(MEM_MRAM, ovf_addr);

	if(write_idx >= WAVELOG_ENTRY_MAX) write_idx = 0;

	if(overflow) return WAVELOG_ENTRY_MAX;
	return write_idx;
}


// Transmit wavelog data via RS232 (chronological order)
void MnTst_WaveLog_Tx(U08 ch)
{
	U16 i, j, idx;
	U32 base_addr, ptr_addr, ovf_addr;
	U16 write_idx, count;
	U08 overflow;
	U32 entry_addr;
	U08 old = SFRPAGE;

	UAT_SetBaudrate(MnOUT_MDB_BAUD_19200);

	if(ch == APP_CH_1)
	{
		base_addr = M_ADDR_WAVELOG_CH1_START;
		ptr_addr = M_ADDR_WAVELOG_PTR_CH1;
		ovf_addr = M_ADDR_WAVELOG_OVF_CH1;
	}
	else
	{
		base_addr = M_ADDR_WAVELOG_CH2_START;
		ptr_addr = M_ADDR_WAVELOG_PTR_CH2;
		ovf_addr = M_ADDR_WAVELOG_OVF_CH2;
	}

	write_idx = MEM_ReadWord(MEM_MRAM, ptr_addr);
	overflow = MEM_ReadByte(MEM_MRAM, ovf_addr);
	if(write_idx >= WAVELOG_ENTRY_MAX) write_idx = 0;
	count = overflow ? WAVELOG_ENTRY_MAX : write_idx;

	if(count == 0) return;

	// RS485 TX mode
	SFRPAGE = CONFIG_PAGE;
	SBIT_RS485_TR = PRT_485_TX_ON;
	DLY_RunMsec(1);

	SFRPAGE = UART0_PAGE;

	// Header (same as EchoAmp)
	UT0_TxByte(0x30);
	UT0_TxByte(0x30);
	UT0_TxByte(0x30);
	UT0_TxByte(0x30);

	// Count (2 bytes, MSB first)
	UT0_TxByte((U08)(count >> 8));
	UT0_TxByte((U08)(count & 0xFF));

	// Send entries in chronological order (oldest first)
	if(overflow)
		idx = write_idx;	// Oldest entry
	else
		idx = 0;

	for(i = 0; i < count; i++)
	{
		entry_addr = base_addr + ((U32)idx * WAVELOG_ENTRY_SIZE);

		for(j = 0; j < WAVELOG_ENTRY_SIZE; j++)
			UT0_TxByte(MEM_ReadByte(MEM_MRAM, entry_addr + j));

		idx++;
		if(idx >= WAVELOG_ENTRY_MAX) idx = 0;

		//MDB_PrcMain();
	}

	// RS485 RX mode
	SFRPAGE = CONFIG_PAGE;
	SBIT_RS485_TR = PRT_485_RX_ON;
	SFRPAGE = old;
}


// WaveLog menu: select CH1/CH2 and transmit
void MnTst_WaveLog(void)
{
	U08 sel;
	U16 count1, count2;
	U08 str1[12], str2[12];
	U08 numStr[8];

	// Get recorded counts
	count1 = MnTst_WaveLog_GetCount(APP_CH_1);
	count2 = MnTst_WaveLog_GetCount(APP_CH_2);

	// Build "CH1(xxxx)" string
	str1[0]='C'; str1[1]='H'; str1[2]='1'; str1[3]='(';
	APP_Num2Str((S32)count1, numStr, 4, 0, FALSE);
	str1[4]=numStr[0]; str1[5]=numStr[1]; str1[6]=numStr[2]; str1[7]=numStr[3];
	str1[8]=')'; str1[9]=0;

	// Build "CH2(xxxx)" string
	str2[0]='C'; str2[1]='H'; str2[2]='2'; str2[3]='(';
	APP_Num2Str((S32)count2, numStr, 4, 0, FALSE);
	str2[4]=numStr[0]; str2[5]=numStr[1]; str2[6]=numStr[2]; str2[7]=numStr[3];
	str2[8]=')'; str2[9]=0;

	MnBOX_DispBox();
	MnBOX_DispStr(MnSYS_LANG_ENG, MnBOX_X06, MnBOX_Y01, F_F, "WaveLog Tx");

	sel = MnBOX_SelArg4(MnSYS_LANG_ENG, 0, MnBOX_X11, str1, MnBOX_X10, str2, 0, "", 0, "", 2);

	if(sel == 0)		MnTst_WaveLog_Tx(APP_CH_1);
	else if(sel == 1)	MnTst_WaveLog_Tx(APP_CH_2);
}

//------------------------------------------------------------------------------------------------------------------------------
//  Local Funtions - Disp. List
//------------------------------------------------------------------------------------------------------------------------------
void TstDp_ListP1(U08* pSel)
{
	U08 *pStr = "   ";
	U08 c  = MnTST_L00_IDLE + 1;
	U08 ft = FT_EN_08x16;
														//   0123456789abcdef0123456789abcde
	MnLST_DispStr(ft, FALSE,	 MnTST_L00_IDLE+1,			"           TEST                ");
	MnLST_DispStr(ft, pSel[c++], MnTST_L01_GLOVAL_CNT+1,	"AutoGain                       ");
	MnLST_DispStr(ft, pSel[c++], MnTST_L02_ECHO_AMP+1,	"Echo Amp Test                  ");
	MnLST_DispStr(ft, pSel[c++], MnTST_L03_WAVELOG+1,	"WaveLog Tx                     ");


	if	(lMnTst.Gloval_fCnt)	pStr = "ON";
	else						pStr = "OFF";

	DpSTR_DrawLin(FT_EN_08x16, pSel[MnTST_L01_GLOVAL_CNT], 180, MnSTR_Y_HEIGHT*1,pStr);	


}



void MnTstDp_List(U08 sel)
{
	U08 i;
	U08 page = MNU_PAGE_01;
	U08 font = FT_EN_08x16;
	U08 pSel[MnTST_LST_MAX] = {0, };

	pSel[sel] = TRUE;

	if		(sel > (MNU_LIST_NUM*2))		page = MNU_PAGE_03;
	else if (sel > (MNU_LIST_NUM*1))		page = MNU_PAGE_02;
	else									page = MNU_PAGE_01;

	if		(sel > (MNU_LIST_NUM*2))		pSel[sel-(MNU_LIST_NUM*2)] = TRUE;
	else if	(sel > (MNU_LIST_NUM*1))		pSel[sel-(MNU_LIST_NUM*1)] = TRUE;
	else									pSel[sel-(MNU_LIST_NUM*0)] = TRUE;

	if(page > MNU_PAGE_01)
		return;

	TstDp_ListP1(pSel);

	for(i=(MnTST_LST_MAX+1); i<=(MNU_LIST_NUM+1); i++)
		MnLST_DispClr(i);

    LDT_UpdBuff(LCD_Y_START,LCD_Y_END);
	DLY_RunMsec(100);


}




void MnTSTCk_Vari(void)
{	
	if(lMnTst.Gloval_fCnt > TRUE)						lMnTst.Gloval_fCnt = FALSE;

}

//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Access Local Variables
//------------------------------------------------------------------------------------------------------------------------------
// Get
U08 MnTST_GetGloval_fCnt(void)	{	return lMnTst.Gloval_fCnt;	}
// Set


//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Memory Access
//------------------------------------------------------------------------------------------------------------------------------
void MnTST_MemLoad(void)
{
	U08 i=0;

	lMnTst.Gloval_fCnt = FLS_Rd1Byte(F102_GLOVAL_CNT);
	


}

void MnTST_MemSave(void)
{
	U08 i = 0;

	FLS_Wr1Byte(F102_GLOVAL_CNT, lMnTst.Gloval_fCnt);

}


void MnTST_MemFtry(void)
{
	U08 i=0;

	FLS_Wr1Byte(F102_GLOVAL_CNT,  FALSE);

}

//------------------------------------------------------------------------------------------------------------------------------
//  Global APIs - Public
//------------------------------------------------------------------------------------------------------------------------------
void MnTST_InitVari(void)
{
	MnTST_MemLoad();
	MnTSTCk_Vari();

}



void MnTST_ProcMain(void)
{
	U32 cnt = 0;
	U08 fDp = FALSE;
	U08 sel = MnTST_L00_IDLE + 1;

	MnTstDp_List(sel);

	do
	{
        if(!_SBIT_BTN_DOWN)
        {
        	if(sel < MnTST_LST_MAX-1)		sel++;
        	else                            sel = MnTST_L00_IDLE+1;
			fDp = TRUE;
        }

        if(!_SBIT_BTN_UP)
        {
        	if(sel > MnTST_L00_IDLE+1)		sel--;
        	else                            sel = MnTST_LST_MAX-1;
			fDp = TRUE;
        }
		


	    if(!_SBIT_BTN_SET)
	    {
			switch(sel)
			{	// Page 1
				case MnTST_L01_GLOVAL_CNT:		MnTst_Global_Cnt();       	break;
				case MnTST_L02_ECHO_AMP:		break;//MnTst_EchoAmp_Test();		break;
				case MnTST_L03_WAVELOG:			MnTst_WaveLog();			break;
				// Page 2
			}
			fDp = TRUE;
	    }

		if(fDp)
		{
			MnTstDp_List(sel);
			BTN_DelayMsec(BTN_WAIT_SET);
			fDp = FALSE;			
		}
	}
	while(_SBIT_BTN_EXIT);
}


//------------------------------------------------------------------------------------------------------------------------------
//  EOF
//------------------------------------------------------------------------------------------------------------------------------

