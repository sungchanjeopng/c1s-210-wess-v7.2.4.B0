//------------------------------------------------------------------------------------------------------------------------------
//  Copyright (C) 2021, WESS-Global Inc., All Rights Reserved.
//
//  The information contained herein is confidential property of WESS-Global Inc. The use, copying, transfer or disclosure of
//  such information is prohibited except by express written agreement with WESS-Global Co.,LTD
//
//  $ Date: 2020-07-13 12:00:00 +0900 $
//------------------------------------------------------------------------------------------------------------------------------

#ifndef ___MEASURE_MAIN_H___
#define ___MEASURE_MAIN_H___

//------------------------------------------------------------------------------------------------------------------------------
//  Includes
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Constant definitions
//------------------------------------------------------------------------------------------------------------------------------
#define	MSR_NUM_ECHO_CHK_START      70      // Start of Echo CHK
#define MSR_ES_S01					1		// Echo Strength Step-1

#define MSR_CALC_M2F_CONST			(0.3280839895)
#define MSR_CALC_F2M_CONST			(3.04800000001219)

// Waveform Log
#define WAVELOG_ENTRY_SIZE			60
#define WAVELOG_ENTRY_MAX			2300

enum {
	MSR_TX_IDLE = 0,
	MSR_TX_RUN,
};

// Sensor Index
enum {
	MSR_SS_IDX_0 = 0,
	MSR_SS_IDX_1,
	MSR_SS_IDX_2,
	MSR_SS_IDX_3,

	MSR_SS_IDX_MAX,
};


//------------------------------------------------------------------------------------------------------------------------------
//  Type definitions
//------------------------------------------------------------------------------------------------------------------------------
typedef struct {
	// Flag
	U08 fAdc_full[2];	// CH1, CH2 separate flags
	// Counter
	U16 cIntv;
	U08 cAvrg;
	// Value
	U08 intv;
	F32 veloc;			// Velocity (Speed of Sound)
	U08 freq;
	S16 sg_thick;		// Sludge Thickness (Height)
	U08 tr_step;
	U08 tvg_idx;
	U08 dly10cm_h;		// OLD: unsigned char delay_10Cm_H_UC_G;
	U08 dly10cm_l;		// OLD: unsigned char delay_10Cm_L_UC_G;
	// Auto Gain
	U08 fauto_gain;		// Auto gain flag (0: off, 1: searching)
	U08 auto_calib;		// Current calibration gain value
	U08 auto_calib_cnt;	// Calibration iteration count
	U08 auto_gain;		// Calculated optimal gain
	U08 auto_gain_cnt;	// Optimal gain index
	U08 current_ch;		// Current measurement channel (0: CH1, 1: CH2)

} LS_MEAS;


//------------------------------------------------------------------------------------------------------------------------------
//  Macros
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Extern global variables
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Extern global APIs
//------------------------------------------------------------------------------------------------------------------------------
// Get Local Variables
extern U08 MEAS_GetFgAdc(U08 ch);
extern U08 MEAS_GetCtAvrg(void);
extern U16 MEAS_GetTvg(U08 num, U08 idx);
extern S16 MEAS_GetSgThick(void);
extern F32 MEAS_GetVeloc(void);
// Set Local Variables
// Operation
extern F32  MEAS_CalcFeet2Meter(U16 feet);
extern F32  MEAS_CalcMeter2Feet(U16 meter);
extern void MEAS_CfgThreshold(U08 ch);
extern void MEAS_CfgSens(U08 sel);
extern void MEAS_SetDacTvg(void);
extern void MEAS_ResetFlag(U08 ch);
extern void MEAS_SetOpr(U08 ch);
// Public
extern void MEAS_InitVari(void);
extern void MEAS_PrcEcho(U08 ch);
extern void MEAS_PrcSub1(U08 ch);
extern void MEAS_ProcMain(void);
// Averaged Waveform
extern void MEAS_SaveAvgWave(U08 ch);
// Waveform Log
extern void MEAS_WaveLog_Clear(void);
extern void MEAS_WaveLog_Save(U08 ch);
// Auto Gain
extern U08  MEAS_AutoGain_CalcSlope(void);
extern U08  MEAS_AutoGain_GetValue(void);
extern U08  MEAS_AutoGain_GetMaxSlope(void);
extern U08  MEAS_AutoGain_GetMinVolt(void);
extern U08  MEAS_AutoGain_GetMaxVolt(void);
extern U16  MEAS_AutoGain_GetMinIdx(void);
extern U16  MEAS_AutoGain_GetMaxIdx(void);
extern U16  MEAS_AutoGain_GetEchoPos(void);
extern U08  MEAS_AutoGain_GetEchoVolt(void);
extern void MEAS_AutoGain_DoMeasure(U08 ch);
extern void MEAS_AutoGain_Search(U08 ch);
// CH1 Analysis (raw ADC 0~255)
extern U08  MEAS_Ch1_GetSlope(void);
extern U08  MEAS_Ch1_GetMinVolt(void);
extern U08  MEAS_Ch1_GetMaxVolt(void);
extern U08  MEAS_Ch1_GetEchoVolt(void);
extern U16  MEAS_Ch1_GetMinIdx(void);
extern U16  MEAS_Ch1_GetMaxIdx(void);




#endif // ___MEASURE_MAIN_H___
//------------------------------------------------------------------------------------------------------------------------------
//  EOF
//------------------------------------------------------------------------------------------------------------------------------

