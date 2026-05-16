//------------------------------------------------------------------------------------------------------------------------------
//  Copyright (C) 2021, WESS-Global Inc., All Rights Reserved.
//
//  The information contained herein is confidential property of WESS-Global Inc. The use, copying, transfer or disclosure of
//  such information is prohibited except by express written agreement with WESS-Global Co.,LTD
//
//  $ Date: 2020-07-13 12:00:00 +0900 $
//------------------------------------------------------------------------------------------------------------------------------

#ifndef ___MEASURE_ANALYZE_H___
#define ___MEASURE_ANALYZE_H___

//------------------------------------------------------------------------------------------------------------------------------
//  Includes
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Constant definitions
//------------------------------------------------------------------------------------------------------------------------------
#define	MsANL_SIG_NUM					200		// OLD: #define	No_of_sig		200		// no of Sig_data_SI_G

enum {
	MsANL_ERR_NONE = 0,
	MsANL_ERR_ECHO,
	MsANL_ERR_TPRT,
};


//------------------------------------------------------------------------------------------------------------------------------
//  Type definitions
//------------------------------------------------------------------------------------------------------------------------------
typedef struct {
	// flag (per channel)
	U08 fEco_chk[APP_CH_MAX];		// Echo Check
	U08 fEco_dly[APP_CH_MAX];		// Echo Delay
	U08 fEco_dtt[APP_CH_MAX];		// Echo Detected
	U08 fEco_trk[APP_CH_MAX];		// Echo Tracking
	U08 fMty_ovr[APP_CH_MAX];		// Empty Over
	U08 fTim_win[APP_CH_MAX];		// Time Window
	U08 fErr[APP_CH_MAX];
	// counter (per channel)
	U08 cEco_wt[APP_CH_MAX];		// Echo Delay Wait(sec)
	U08 cEcho[APP_CH_MAX];
	U16 cErr_tw[APP_CH_MAX];
	U16 cErr_eco[APP_CH_MAX];
	// value (per channel)
	S16 level_mt[APP_CH_MAX];
	S16 level_ft[APP_CH_MAX];
	S16 dista_mt[APP_CH_MAX];		// Distance (Meter)
	S16 dista_ft[APP_CH_MAX];		// Distance (Feet)
	S16 dist_1st[APP_CH_MAX];
	S16 dist_mod[APP_CH_MAX];
	U16 empty;
	U16 damp_num[APP_CH_MAX];
	U16 trhd_pct[APP_CH_MAX];		// Threshold Percent
	U08 err_stat[APP_CH_MAX];		// Error Status
	U16 tm_wd_hi[APP_CH_MAX];		// Time Window - High
	U16 tm_wd_lo[APP_CH_MAX];		// Time Window - Low

} LS_MsANL;


//------------------------------------------------------------------------------------------------------------------------------
//  Macros
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Extern global variables
//------------------------------------------------------------------------------------------------------------------------------


//------------------------------------------------------------------------------------------------------------------------------
//  Extern global APIs
//------------------------------------------------------------------------------------------------------------------------------
// Get Flag
extern U08 MsANL_GetFgEcoChk(U08 ch);
extern U08 MsANL_GetFgEcoDly(U08 ch);
extern U08 MsANL_GetFgTimWin(U08 ch);
extern U08 MsANL_GetFgEcoDtt(U08 ch);
extern U08 MsANL_GetFgEcoTrk(U08 ch);
extern U08 MsANL_GetFgErr(U08 ch);
// Get Counter
extern U08 MsANL_GetCtEcho(U08 ch);
// Get Value
extern S16 MsANL_GetLevelMt(U08 ch);
extern S16 MsANL_GetLevelFt(U08 ch);
extern S16 MsANL_GetDistaMt(U08 ch);
extern S16 MsANL_GetDistaFt(U08 ch);
extern U16 MsANL_GetDampNum(U08 ch);
extern U32 MsANL_GetDampSum(U08 ch);
extern S16 MsANL_GetDist1st(U08 ch);
extern S16 MsANL_GetDistMod(U08 ch);
extern U16 MsANL_GetEmpty(void);
extern U16 MsANL_GetTrhdPct(U08 ch);
extern U08 MsANL_GetErrStat(U08 ch);
// Set Local Variables
extern void MsANL_SetFgTimWin(U08 ch, U08 flg);
extern void MsANL_SetCtEcho(U08 ch, U08 cnt);
extern void MsANL_SetDistaMt(U08 ch, S16 val);
extern void MsANL_SetDistMod(U08 ch, S16 val);
// Operation
extern void MsANL_ResetFlag(U08 ch);
extern void MsANL_ResetTimer(U08 ch);
extern void MsANL_InitVari(void);
extern void MsANL_Proc1Sec(void);
extern void MsANL_CheckErr(U08 ch);
extern void MsANL_CalcLevel(U08 ch);
extern void MsANL_TrackingSignal(U08 ch);
extern void MsANL_ProcSignal(U08 ch);

extern void ANZ_ChkEcho_Level(U08 ch);
extern void ANZ_SetEmptyPct(U08 pct);
extern void ANZ_SetTw(U08 ch);
extern void ANZ_CalcTrshd(U08 ch);
extern void ANZ_CalcDamp(U08 ch);



#endif // ___MEASURE_ANALYZE_H___
//------------------------------------------------------------------------------------------------------------------------------
//  EOF
//------------------------------------------------------------------------------------------------------------------------------

