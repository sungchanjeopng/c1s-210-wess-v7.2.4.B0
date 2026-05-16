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

#ifndef ___ADC_MAIN_H___
#define ___ADC_MAIN_H___

//--------------------------------------------------------------------------------------------------
//  Includes
//--------------------------------------------------------------------------------------------------


//--------------------------------------------------------------------------------------------------
//  Constant definitions
//--------------------------------------------------------------------------------------------------
#define ADC_DATA_MAX    2200    // OLD: #define Number_of_Index_ENV100	1100	// ENV100 Number of AD index
#define ADC_RAW_SAMPLES 1100    // RAW Profile samples per channel (1100 * 100 = 110,000 bytes)


//--------------------------------------------------------------------------------------------------
//  Type definitions
//--------------------------------------------------------------------------------------------------


//--------------------------------------------------------------------------------------------------
//  Macros
//--------------------------------------------------------------------------------------------------


//--------------------------------------------------------------------------------------------------
//  Extern global variables
//--------------------------------------------------------------------------------------------------
extern U08 gAd_data[ADC_DATA_MAX];  // CH1: XDATA, CH2: MRAM


//--------------------------------------------------------------------------------------------------
//  Extern global APIs
//--------------------------------------------------------------------------------------------------
extern void AD0_InitBoot(void);
extern void ADC_InitVari(void);
extern U16  AD0_GetRegs(U08 idx);
extern void ADC_WriteRaw(U08 ch);
extern void ADC_AvrgRaw(U08 ch,U08 sel);
extern void ADC_ProcSmooth(U08 ch, U16 num, U16 size);
extern void ADC_PrcEcho(U08 ch, U08 save_mram);
// MRAM Access Functions (All channels use MRAM)
extern U16  ADC_GetMaxIdx(void);
extern U32  ADC_GetMramAddr(U08 ch);
extern U08  ADC_GetData(U08 ch, U16 idx);
extern void ADC_SetData(U08 ch, U16 idx, U08 val);
extern void ADC_CopyToMRAM(U08 ch);
extern void ADC_LoadFromMRAM(U08 ch);



#endif // ___ADC_MAIN_H___

// EOF

