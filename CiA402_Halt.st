/*********************************************************************************** 
*                       CiA402_Halt
*
*   This function block brings all motion to a Stop for a CiA-402 axis and leaves the 
*   axis in the OperationEnabled (energized) state. 
*
*   It does so by activating Bit8 of the Control Word, which is the HALT command.
*   This bit performs a HALT for all modes according to the Halt Option Code set in 605Dh.
*
*   Use the CiA402_SetMotionOptions Function Block prior to executing CiA402_Halt
*   to set the Profile Deceleration, QuickStop Deceleration and Halt Options.
*
*   This function block also interrupts and aborts any other CiA-402 motion function blocks in progress. 
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)
R_TRIG_Exe(CLK:=Execute);


// This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)
// IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error));

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Exe.Q THEN
    Step                := 10;
    BusError            := False;
    DeviceError         := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
 
    //---------- State Check -------------
    //---------------------------------------------------
    // HALT execution takes place in the OperationEnabled state only
    
    IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
        StateError  := True;
    
    END_IF;
    
    
    //---------- Mode Check -------------
    //---------------------------------------------------
    // The axis must be in a Mode that allows operation, or Not in a mode that prohibits operation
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
        10  - Cyclic Sync Torque    (CST)
    */

    // n/a Device can be Halted while in any mode, that is the purpose of this FB
   /*
    IF ... THEN
        ModeError := True;
    END_IF;
    */ 


    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // n/a The purpose of this FB is to stop any motion in progress
   /*
    IF ... THEN
        MotionError := True;
    END_IF;
    */ 


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    
    // n/a There are no FB Inputs to validate
    /* 
    IF ... THEN
        InputError := True;
    END_IF;
    */ 
    
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND (BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)
IF iActive AND NOT(Error) THEN
    CASE Step OF
        
        10: // Halt the Axis
            CiA402_Axis.AxisInfo_CiA402.FBCmd.Halt := True;
            
            // Abort any other motion blocks in progess until this motion block takes control
            CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort := TRUE;
            
            Step := 20;
            
        20: //Wait to be stopped. 
            IF CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b10 THEN // This bit means complete for All Modes
                CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4 := FALSE; //be sure to turn OFf the start motion bit.
                Step := 30;
            
            END_IF;
            
            //Monitor for leaving enabled state unexpectedly
            IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
                StateError  := True;
                Step        := 999; // User will have to re-toggle the Execute input
            
            END_IF;
        
        30: //Return to Profile Position Mode
            /* If left in Profile Torque or Profile Velocity, then removing HALT will automatically resume
                the torque or speed in the setpoint registers. Returning to Profile Position instead will hold 
                the current position. */
                
            CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Req := CiA402_OPmode#ProfilePosition;
            
            IF CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#ProfilePosition THEN
                Step := 40;
                
            END_IF;
            
        40: //Done
            Complete        := TRUE;
            CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort             := FALSE;
            CiA402_Axis.AxisInfo_CiA402.FBsts.HomingActive      := FALSE;
            CiA402_Axis.AxisInfo_CiA402.FBsts.MotionActive      := FALSE;
             
    END_CASE    
    
ELSE
	(*  Clear Your Outputs Here when disabled  *)
	Step           := 0;
	Complete       := FALSE;
	CiA402_Axis.AxisInfo_CiA402.FBCmd.Halt     := FALSE;
    CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort    := FALSE;
    CiA402_Axis.AxisInfo_CiA402.FBsts.HomingActive    := FALSE;
    CiA402_Axis.AxisInfo_CiA402.FBsts.MotionActive    := FALSE;
	
END_IF;


(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)
IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414;  END_IF;
    IF DeviceError          THEN ErrorID := UINT#101;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF StateError           THEN ErrorID := UINT#102;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
ELSE
	ErrorID := UINT#0; 
END_IF;


(*********************************************************************************************************************************************)
(*****************************************************          Set Done Output         ******************************************************)
(*********************************************************************************************************************************************)
Done := (Complete OR (Execute AND Done)) AND NOT Error;


(*********************************************************************************************************************************************)
(*****************************************************          Set Busy Output         ******************************************************)
(*********************************************************************************************************************************************)
Busy    := iActive AND NOT(Done OR Error);


