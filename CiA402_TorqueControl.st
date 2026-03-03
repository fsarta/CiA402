/*********************************************************************************** 
*                       CiA402_TorqueControl
*
*   This function block places the CiA-402 axis in Profile Torque Mode.
*
*   Torque command is sent into the register for Target Torque (6071h)
*   Torque ramp is sent into the register for Torque Slope (6087h) [torque units / sec]
*
*   By default, only the TargetTorque (6071h) is included in the PDO mapping. If the default mapping is used, 
*   then the programmer will need to set the values for Torque Slope (6087h) Positive Torque Limit (60E0), and
*   Negative Torque Limit (60E1h) separately and ahead of time via SDO Write. 
*   SDO writes can take an inconsistent amount of time to complete. 
*
*   In this example program, faster, more consistent operation was desired. Therefore, the following changes were
*   made to the PDO Mapping in 1st Receive 0x1600 PDO Mapping. Note that this product supports up to 
*   16 objects per Mapping and 2 active Maps:
*       - Removed Max Torque (6072h). This register is now set in CiA402_SetMotionOptions
*       - Removed Velocity Offset(60B1h). This is used in Cyclic Synchronous modes
*       - Removed Torque Offset(60B2h). This is used in Cyclic Synchronous modes
*       - Added Profile Velocity (6081h)
*       - Added Profile Acceleration (6083h)
*       - Added Profile Deceleration (6084h)
*       - Added Torque Slope (6087h)
*
*   Global variables were attached to these process items in the Data List for the axis.
*
************************************************************************************/

/*

ALSO NEED TO EXPLAIN ABOUT Pn002 SETTINGS THAT ENABLE LIMITS DURING TORQUE MODE BY DEFAULT


*/

(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)
R_TRIG_Exe(CLK:=Execute);

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(AtTorque) AND NOT(Error) AND NOT(CommandAborted) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(AtTorque) AND NOT(Error) AND NOT(CommandAborted));

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time
IF R_TRIG_Exe.Q THEN
    Step := 10;
    BusError            := False;
    DeviceError         := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
    StationAddress      := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress      := WORD#16#1;
    Scaler              := CiA402_Axis.AxisInfo.DriveConversion.posScale;
    TorqueScaler        := CiA402_Axis.AxisInfo.DriveConversion.torqueScale;
    TorqueTarget        := Torque; // Capture the initial value of the command for later comparison
 
    // Capture the Starting Actual Position   

    //---------- State Check -------------
    //---------------------------------------------------
    // Must be in the Operation Enabled state to command motion
    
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
    // The Mode will be changed to Profile Velocity mode when this block executes. 
    /*
    IF ... THEN // A Mode change is already in progress
        ModeError := True;
   
    END_IF;
    */

    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // Do not interrupt a Homing command that is in-progress 
    // Don't start if a Halt Command or a Stopping Process is active
    IF CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive OR 
        CiA402_Axis.AxisInfo_CiA402.FBCmd.Halt OR
        CiA402_Axis.AxisInfo_CiA402.FBSts.StoppingActive THEN
        MotionError     := True;
    
    END_IF;


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    
    IF (Velocity * Scaler) > LREAL#2147483647.0 OR
       (Velocity * Scaler) < LREAL#-2147483648.0 THEN
        InputError := True;
    END_IF;
        
    IF (Acceleration <= 0.0) OR  
          (Acceleration * Scaler) > LREAL#4294967295.0 THEN
        InputError := True;
    END_IF;
        
    IF (Deceleration <= 0.0) OR  
          (Deceleration * Scaler) > LREAL#4294967295.0 THEN
        InputError := True;
    END_IF;

    IF (Torque * TorqueScaler) > REAL#32767.0 OR
          (Torque * TorqueScaler) < LREAL#-32768.0 THEN
        InputError := True;
    END_IF;
 
    IF (TorqueRamp < 0.0) OR
          (TorqueRamp * TorqueScaler) > LREAL#4294967295.0 THEN
        InputError := True;
    END_IF;
  
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND(BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)
IF iActive AND NOT(Error)AND NOT(CommandAborted) THEN
    //Monitor for leaving enabled state unexpectedly
    IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
        CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive := FALSE;
        StateError  := True;
        Step        := 999; // User will have to re-toggle the Execute input
    
    END_IF;

    CASE Step OF
        
        10: //Start the move
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := False; // Must toggle this bit to start new motion
 
            CiA402_Axis.AxisInfo_CiA402.SpeedLimit      := Velocity;
            CiA402_Axis.AxisInfo.Acceleration.Commanded := Acceleration;
            CiA402_Axis.AxisInfo.Deceleration.Commanded := Deceleration;
            CiA402_Axis.AxisInfo.Torque.Commanded       := Torque;
            CiA402_Axis.AxisInfo_CiA402.TorqueRamp      := TorqueRamp;            
            
            // Profile Position Control Bits
            /***************************
               Bit9    Bit5            Bit4
               n/a      n/a             n/a Torque Move will start immediately when the mode is changed.
               n/a      n/a             n/a Be sure ALL parameters are set before mode is changed
               n/a      n/a             n/a
                                           
            Bit6: n/a
            */
               
            
            // Abort any other motion blocks in progess until this motion block takes control
            IgnoreAbort := TRUE;
            CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort := TRUE;
 
            CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Req      := CiA402_OPmode#ProfileTorque;
            CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive       := TRUE;

            IF CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#ProfileTorque THEN
                Step := 20;
 
            END_IF;
 
  
        20: //Check for when the commanded torque is reached
        
            // Profile Torque Status Bits
            /***************************
            Bit10: Target Reached. (Not during Halt)        0 = not reached, 1 = reached
                                   (During Halt)            0 = Decelerating, 1 = Stopped
            Bit12: n/a                                         
                                                            
            Bit13: n/a
            
            */
          
            IF IgnoreAbort THEN 
                IgnoreAbort := FALSE;
                CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort := FALSE;
            
            END_IF;
            
            //Monitor for Torque in-Range
            /* Since there is no built-in completion bit, check if actual torque is within
                2% of setpoint. The user may need to modify this section for improved 
                signal stability
            */
            TorqueWindow := ABS(TorqueTarget * 0.02);
            IF ABS(CiA402_Axis.AxisInfo.Torque.Actual - TorqueTarget) <= TorqueWindow THEN // Torque Target Reached
                Step := 50;
                
            END_IF;
            
 
        50: //Set Done Output
            Complete   := TRUE;

    END_CASE    
ELSE
	(*  Clear Your Outputs Here when disabled  *)
	Step       :=INT#0;
	Complete   := FALSE;
    
END_IF;


(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)
IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414; END_IF;
    IF DeviceError          THEN ErrorID := UINT#101; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF StateError           THEN ErrorID := UINT#102; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
 ELSE
	ErrorID := UINT#0; 
END_IF;


(*********************************************************************************************************************************************)
(************************************************          Set CommandAborted Output         *************************************************)
(*********************************************************************************************************************************************)
CommandAborted := iActive AND (CommandAborted OR 
                              (CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort AND NOT IgnoreAbort) OR
                               CiA402_Axis.AxisInfo_CiA402.FBcmd.Stop OR CiA402_Axis.AxisInfo_CiA402.FBcmd.Halt) 
                          AND NOT Error;

(*********************************************************************************************************************************************)
(*****************************************************          Set Done Output         ******************************************************)
(*********************************************************************************************************************************************)
AtTorque := (Complete OR (Execute AND AtTorque)) AND NOT (Error OR CommandAborted);


(*********************************************************************************************************************************************)
(*****************************************************          Set Busy Output         ******************************************************)
(*********************************************************************************************************************************************)
Busy    := iActive AND NOT (AtTorque OR CommandAborted OR Error);
Active  := Busy;

