
/*********************************************************************************** 
*   Mode Display
*
*   Mode changes are executed by the individual Function Blocks
*
************************************************************************************/

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)
// n/a

/*
CiA-402 Modes and Mode Numbers

0   - No mode change or no mode assigned
1   - Profile Position (PP)
2   - Reserved (continue previous mode)
3   - Profile Velocity Mode (PV)
4   - Torque Profile (TQ)
5   - n/a
6   - Homing (HM)
7   - Interpolated Position (IP) 
8   - Cyclic Sync Position (CSP). This is the DEFAULT MODE for Yaskawa Servos
9   - Cyclic Sync Velocity (CSV)
10  - Cyclic Sync Torque   (CST)
*/

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)

If Enable AND CommsOK Then
    //--------- Display the Current Mode ---------
    //---------------------------------------------------
    TempModeNum := CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur;
    
    CASE TempModeNum OF
        1:  TempModeDesc    := 'Profile Position';
        2:  TempModeDesc    := 'Continue Previous';
        3:  TempModeDesc    := 'Profile Velocity';
        4:  TempModeDesc    := 'Torque Profile';
        5:  TempModeDesc    := 'n/a';
        6:  TempModeDesc    := 'Homing';
        7:  TempModeDesc    := 'Interpolated Position';
        8:  TempModeDesc    := 'Cyclic Sync Position';
        9:  TempModeDesc    := 'Cyclic Sync Velocity';
        10: TempModeDesc    := 'Cyclic Sync Torque';

    ELSE
        TempModeNum         := 999;
        TempModeDesc        := 'Unsupported Mode Number';
    
    END_CASE;
ELSE
    TempModeNum         := 999;
    TempModeDesc        := 'No Mode Info Available';
   
End_if;

(*********************************************************************************************************************************************)
(*****************************************************          Set Outputs         ******************************************************)
(*********************************************************************************************************************************************)
ModeNum     := TempModeNum;
ModeDesc    := TempModeDesc;

